#include "core/cam_package.h"

#include <QFile>
#include <QMessageAuthenticationCode>
#include <QtEndian>
#include <openssl/evp.h>
#include <openssl/rand.h>

#include <algorithm>
#include <array>
#include <cstring>
#include <limits>
#include <memory>
#include <stdexcept>

namespace cam {
namespace {

// FUN_1400b97b0 / FUN_1400ba880. The authenticated header is little-endian.
constexpr char magic[] = "CAMENC1";
constexpr size_t salt_offset = 12, nonce_offset = 28, length_offset = 40;
constexpr size_t header_size = 44, tag_size = 16;
using Cipher = std::unique_ptr<EVP_CIPHER_CTX, decltype(&EVP_CIPHER_CTX_free)>;

QByteArray package_key(std::string_view salt) {
    QFile key_file(qEnvironmentVariable("CAM_PACKAGE_KEY_FILE"));
    if (key_file.fileName().isEmpty() || !key_file.open(QIODevice::ReadOnly))
        throw std::runtime_error("读取封装 CAM 需要通过 CAM_PACKAGE_KEY_FILE 提供授权的 32 字节密钥文件");
    QByteArray master = key_file.read(33);
    if (master.size() != 32)
        throw std::runtime_error("CAM_PACKAGE_KEY_FILE 应为 32 字节的二进制密钥文件");
    QByteArray intermediate = QMessageAuthenticationCode::hash(
        QByteArrayView(salt.data(), salt.size()), master, QCryptographicHash::Sha256);
    OPENSSL_cleanse(master.data(), master.size());
    QByteArray result = QMessageAuthenticationCode::hash("cam-package-v1/aes-256-gcm", intermediate,
                                                         QCryptographicHash::Sha256);
    OPENSSL_cleanse(intermediate.data(), intermediate.size());
    return result;
}

void crypt(bool encrypt, const char* header, const char* input, char* output, size_t size, char* tag) {
    auto* aad = reinterpret_cast<const unsigned char*>(header);
    Cipher ctx(EVP_CIPHER_CTX_new(), EVP_CIPHER_CTX_free);
    QByteArray key = package_key(std::string_view(header + salt_offset, 16));
    bool initialized = ctx && EVP_CipherInit_ex(ctx.get(), EVP_aes_256_gcm(), nullptr,
                          reinterpret_cast<const unsigned char*>(key.constData()), aad + nonce_offset, encrypt) == 1;
    OPENSSL_cleanse(key.data(), key.size());
    int written = 0;
    if (!initialized || EVP_CipherUpdate(ctx.get(), nullptr, &written, aad, header_size) != 1)
        throw std::runtime_error("封装 CAM 加解密初始化失败");
    size_t offset = 0;
    while (offset < size) {
        const int count = static_cast<int>(std::min<size_t>(size - offset, 1024 * 1024));
        if (EVP_CipherUpdate(ctx.get(), reinterpret_cast<unsigned char*>(output + offset), &written,
                             reinterpret_cast<const unsigned char*>(input + offset), count) != 1 || written != count)
            throw std::runtime_error("封装 CAM 数据处理失败");
        offset += count;
    }
    std::array<unsigned char, EVP_MAX_BLOCK_LENGTH> tail{};
    if ((!encrypt && EVP_CIPHER_CTX_ctrl(ctx.get(), EVP_CTRL_GCM_SET_TAG, tag_size, tag) != 1) ||
        EVP_CipherFinal_ex(ctx.get(), tail.data(), &written) != 1 || written != 0)
        throw std::runtime_error("封装 CAM 认证失败，请核对工程文件和密钥");
    if (encrypt && EVP_CIPHER_CTX_ctrl(ctx.get(), EVP_CTRL_GCM_GET_TAG, tag_size, tag) != 1)
        throw std::runtime_error("封装 CAM 认证标签生成失败");
}

} // namespace

bool is_cam_package(std::string_view data) {
    return data.starts_with(std::string_view(magic, sizeof(magic)));
}

std::string decode_cam_package(std::string_view data) {
    if (!is_cam_package(data) || data.size() < header_size + tag_size)
        throw std::runtime_error("封装 CAM 文件头不完整");
    if (qFromLittleEndian<quint32>(data.data() + sizeof(magic)) != 1)
        throw std::runtime_error("封装 CAM 版本或标志无效");
    const size_t size = qFromLittleEndian<quint32>(data.data() + length_offset);
    if (size != data.size() - header_size - tag_size)
        throw std::runtime_error("封装 CAM 文件长度不符");
    std::array<char, tag_size> tag;
    std::memcpy(tag.data(), data.data() + header_size + size, tag.size());
    std::string plain(size, '\0');
    crypt(false, data.data(), data.data() + header_size, plain.data(), size, tag.data());
    return plain;
}

std::string encode_cam_package(std::string_view text) {
    if (text.size() > std::numeric_limits<quint32>::max())
        throw std::runtime_error("工程超出封装 CAM 大小限制");
    std::string data(header_size + text.size() + tag_size, '\0');
    std::memcpy(data.data(), magic, sizeof(magic));
    qToLittleEndian<quint32>(1, data.data() + sizeof(magic));
    if (RAND_bytes(reinterpret_cast<unsigned char*>(data.data() + salt_offset), 16 + 12) != 1)
        throw std::runtime_error("封装 CAM 无法生成随机盐和 nonce");
    qToLittleEndian<quint32>(static_cast<quint32>(text.size()), data.data() + length_offset);
    crypt(true, data.data(), text.data(), data.data() + header_size, text.size(),
          data.data() + header_size + text.size());
    return data;
}

} // namespace cam
