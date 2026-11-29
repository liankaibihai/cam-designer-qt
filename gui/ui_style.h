#pragma once

#include <QStyle>
#include <QWidget>
#include <string>
#include <unordered_map>

namespace cam::gui {

inline void repolish_widget(QWidget* w) {
    if (!w || !w->style()) return;
    w->style()->unpolish(w);
    w->style()->polish(w);
    w->update();
}

inline const char* kUiV2StyleSheet = R"QSS(
QWidget#root {
    background: #F0F0F0;
}

QFrame#header {
    background: #FFFFFF;
    border: 1px solid #7D7D7D;
}

QFrame[panel="true"] {
    background: #FFFFFF;
    border: 1px solid #7D7D7D;
}

QFrame[panel="card"] {
    background: #FFFFFF;
    border: 1px solid #C9D0D8;
    border-left: 3px solid #2F6FED;
    border-radius: 6px;
}

QFrame#topPanelHeader {
    background: #F6F8FA;
    border: none;
    border-bottom: 1px solid #DCE2E8;
    border-top-left-radius: 5px;
    border-top-right-radius: 5px;
}

QLabel#topPanelTitle {
    background: transparent;
    border: none;
    color: #1F2933;
    padding-left: 2px;
}

QFrame[group="true"] {
    background: #FFFFFF;
    border: 1px solid #7D7D7D;
}

QFrame[plot="true"] {
    background: #FFFFFF;
    border: 1px solid #7D7D7D;
}

QLabel {
    background: transparent;
    border: none;
    color: #000000;
}

QLabel[role="appTitle"],
QLabel[role="appVersion"] {
    color: #FF0000;
    font-size: 16pt;
    font-weight: bold;
}

QLabel[role="section"] {
    font-size: 12pt;
    font-weight: bold;
}

QLabel[role="field"] {
    font-size: 10pt;
}

QLabel[role="hint"] {
    font-size: 9pt;
    color: #555555;
}

QLabel[role="status"] {
    font-size: 9pt;
    color: #333333;
}

QLabel[role="legend"] {
    font-size: 8pt;
    color: #000000;
}

QPushButton[button="true"],
QPushButton[button="primary"],
QPushButton[button="warning"],
QPushButton[primary="true"],
QPushButton[warning="true"] {
    background: #F5F5F5;
    border: 1px solid #7D7D7D;
    border-radius: 5px;
    padding: 1px 8px;
    min-height: 18px;
    color: #000000;
}

QPushButton[button="true"]:hover,
QPushButton[button="primary"]:hover,
QPushButton[button="warning"]:hover,
QPushButton[primary="true"]:hover,
QPushButton[warning="true"]:hover {
    background: #EAEAEA;
}

QPushButton[button="true"]:pressed,
QPushButton[button="primary"]:pressed,
QPushButton[button="warning"]:pressed,
QPushButton[primary="true"]:pressed,
QPushButton[warning="true"]:pressed {
    background: #DCDCDC;
}

QPushButton[button="true"]:disabled,
QPushButton[button="primary"]:disabled,
QPushButton[button="warning"]:disabled,
QPushButton[primary="true"]:disabled,
QPushButton[warning="true"]:disabled {
    background: #F0F0F0;
    color: #999999;
}

QPushButton[button="primary"],
QPushButton[primary="true"] {
    font-weight: bold;
}

QPushButton[state="reverse"] {
    background: #00FF00;
}

QPushButton[state="reverse"]:hover {
    background: #66FF66;
}

QPushButton[state="reverse"]:pressed {
    background: #00CC00;
}

QPushButton[button="warning"],
QPushButton[warning="true"],
QPushButton[state="warning"] {
    background: #FFFF00;
    color: #000000;
    border: 1px solid #000000;
}

QPushButton[button="warning"]:hover,
QPushButton[warning="true"]:hover,
QPushButton[state="warning"]:hover {
    background: #FFFF66;
    color: #000000;
    border: 1px solid #000000;
}

QPushButton[state="warning"]:pressed {
    background: #E6E600;
    color: #000000;
    border: 1px solid #000000;
}

QPushButton[state="busy"] {
    background: #FFBF33;
}

QPushButton[state="busy"]:hover {
    background: #FFD066;
}

QPushButton[state="busy"]:pressed {
    background: #E6A82E;
}

QLineEdit[field="true"],
QComboBox[field="true"],
QSpinBox[field="true"],
QDoubleSpinBox[field="true"] {
    background: #FFFFFF;
    border: 1px solid #7D7D7D;
    border-radius: 0;
    padding: 0 4px;
    min-height: 16px;
    color: #000000;
    selection-background-color: #3399FF;
    selection-color: #FFFFFF;
}

QLineEdit[field="true"]:focus,
QComboBox[field="true"]:focus,
QSpinBox[field="true"]:focus,
QDoubleSpinBox[field="true"]:focus {
    border: 1px solid #3399FF;
}

QLineEdit[field="true"]:disabled,
QComboBox[field="true"]:disabled,
QSpinBox[field="true"]:disabled,
QDoubleSpinBox[field="true"]:disabled {
    background: #F0F0F0;
    color: #999999;
}

QLineEdit[field="true"][state="warning"],
QComboBox[field="true"][state="warning"],
QSpinBox[field="true"][state="warning"],
QDoubleSpinBox[field="true"][state="warning"] {
    background: #FFFF00;
}

QLineEdit[field="true"][state="reverse"],
QComboBox[field="true"][state="reverse"],
QSpinBox[field="true"][state="reverse"],
QDoubleSpinBox[field="true"][state="reverse"] {
    background: #CCFFCC;
}

QTextEdit[role="message"],
QTextEdit[role="log"],
QTextEdit[role="auth"] {
    background: #FFFFFF;
    border: 1px solid #7D7D7D;
    padding: 2px;
    color: #000000;
    selection-background-color: #3399FF;
    selection-color: #FFFFFF;
}

QTextEdit[role="message"][state="success"],
QTextEdit[role="log"][state="success"],
QTextEdit[role="auth"][state="success"] {
    background: #CCFFCC;
}

QTextEdit[role="message"][state="warning"],
QTextEdit[role="log"][state="warning"],
QTextEdit[role="auth"][state="warning"],
QTextEdit[role="message"][state="busy"],
QTextEdit[role="log"][state="busy"],
QTextEdit[role="auth"][state="busy"] {
    background: #FFFF00;
}

QTextBrowser[role="auth"] {
    background: #FFFFFF;
    border: 1px solid #7D7D7D;
    padding: 2px;
    color: #000000;
}

QTextBrowser[role="auth"][state="success"] {
    background: #CCFFCC;
}

QTextBrowser[role="auth"][state="warning"],
QTextBrowser[role="auth"][state="busy"] {
    background: #FFFF00;
}

QTextBrowser[role="auth"][auth="authorized"] {
    color: #1a6b1a;
}

QTextBrowser[role="auth"][auth="unauthorized"] {
    color: #a22;
}

QTableWidget#dataTable {
    background: #FFFFFF;
    border: 1px solid #7D7D7D;
    gridline-color: #B0B0B0;
    color: #000000;
    selection-background-color: #3399FF;
    selection-color: #FFFFFF;
}

QTableWidget#dataTable::item {
    padding: 0 2px;
}

QHeaderView::section {
    background: #F5F5F5;
    border: 1px solid #7D7D7D;
    padding: 1px 3px;
    font-size: 9pt;
    font-weight: normal;
    color: #000000;
}

QTableCornerButton::section {
    background: #F5F5F5;
    border: 1px solid #7D7D7D;
}

QToolTip {
    background: #FFF8D6;
    border: 1px solid #7D7D7D;
    padding: 4px 6px;
    color: #000000;
}

QTextEdit#logBox {
    background: #FFFFFF;
    border: 1px solid #7D7D7D;
    color: #1f1f1f;
}

QScrollBar:vertical {
    background: transparent;
    width: 10px;
    margin: 2px 2px 2px 2px;
    border: none;
}

QScrollBar::handle:vertical {
    background: #B8B8B8;
    border-radius: 4px;
    min-height: 28px;
}

QScrollBar::handle:vertical:hover {
    background: #9E9E9E;
}

QScrollBar::handle:vertical:pressed {
    background: #7F7F7F;
}

QScrollBar::add-line:vertical,
QScrollBar::sub-line:vertical {
    height: 0px;
    background: transparent;
    border: none;
}

QScrollBar::add-page:vertical,
QScrollBar::sub-page:vertical {
    background: transparent;
}

QScrollBar:horizontal {
    background: transparent;
    height: 10px;
    margin: 2px 2px 2px 2px;
    border: none;
}

QScrollBar::handle:horizontal {
    background: #B8B8B8;
    border-radius: 4px;
    min-width: 28px;
}

QScrollBar::handle:horizontal:hover {
    background: #9E9E9E;
}

QScrollBar::handle:horizontal:pressed {
    background: #7F7F7F;
}

QScrollBar::add-line:horizontal,
QScrollBar::sub-line:horizontal {
    width: 0px;
    background: transparent;
    border: none;
}

QScrollBar::add-page:horizontal,
QScrollBar::sub-page:horizontal {
    background: transparent;
}
)QSS";

inline const std::unordered_map<std::string, std::string>& fieldHelpMap() {
    static const std::unordered_map<std::string, std::string> kHelp = {
        {"car_type", "小车转向/凸轮推杆机构类型 (1..5)：\n1: 推面、推动点都在滑块上\n2: 推面、齿条都在滑块上\n3: 推面在滑块上，推动点连前轮竖轴\n4: 推面、推动点都连前轮竖轴\n5: 斜推滚子包络机构"},
        {"dh", "主动轮直径 dh（单位 mm，正数）。\n影响路线位移与所需传动比 i_needed，修改后自动重算。"},
        {"i_total", "总传动比：凸轮转一圈时主动轮转动的圈数。\n总传动比不足时无法跑完全程，正向计算会自动抬升至 floor(i_needed*1.03)+1。"},
        {"c", "转向偏距 c（mm，|c| >= 1e-12）：推动点运动直线/半径到前轮竖轴的距离。\n该参数微量变化会导致路线剧变，建议配合微调机构使用。"},
        {"r", "滚子半径 r（mm，正数）：与凸轮接触的圆柱推杆/轴承半径。"},
        {"d", "基圆直径 d（mm，正数）：前轮直行基准态下推面中轴到凸轮中轴距离的两倍。\n基圆越小压力角越大；基圆越大凸轮稳定性越低。"},
        {"f", "凸轮中间平面到前轮竖轴的距离/厚度 f（mm，仅斜推型 car_type=5 使用）。"},
        {"vc_angle", "初始车头方向角 vc_angle（°）。若与前两个有效打卡点连线偏差超过 60°，会自动吸附到最近的 45° 罗盘方向。"},
        {"driving_x", "主动轮相对前轮原点车体坐标系 X（mm）。支持在右下“小车参考图”中直接拖动（步长 0.1mm）。"},
        {"driving_y", "主动轮相对前轮原点车体坐标系 Y（mm，需 <= 0 位于车轴后方）。"},
        {"driven_x", "从动轮相对前轮原点车体坐标系 X（mm）。支持在右下“小车参考图”中直接拖动。"},
        {"driven_y", "从动轮相对前轮原点车体坐标系 Y（mm）。"},
        {"sensor_x", "传感器相对前轮原点车体坐标系 X（mm）。传感器轨迹与打卡点直接匹配计算误差。"},
        {"sensor_y", "传感器相对前轮原点车体坐标系 Y（mm）。"},
        {"xmin", "场地画布 X 轴下限（mm，需 < xmax）。"},
        {"xmax", "场地画布 X 轴上限（mm，需 > xmin）。"},
        {"ymin", "场地画布 Y 轴下限（mm，需 < ymax）。"},
        {"ymax", "场地画布 Y 轴上限（mm，需 > ymin）。"},
        {"train_times", "训练轮数（正整数，默认 500）。建议不少于 200；可随时按“停止”终止并在本轮结束后保留最优解。"},
        {"control_points_num", "目标控制点数量（10..1000，默认 50，>100 会黄框提示）。\n修改后于下次点击“创建/生成路线”时重采样生效。"},
        {"segments_num", "每两个控制点之间的贝塞尔采样细分数（3..10000，默认 100）。\nAI 训练建议 5~100；反推/导出建议 500~2000，总点数上限约 120 万。"},
        {"bezier_index", "滑动窗口贝塞尔阶数上限 K（2..1000，常用 7~10，默认 10）。阶数过低易锯齿，过高增耗算力。"},
        {"gradient_force", "方向搜索初始步长（正数，默认 16）。前期大步快速收敛，卡住时自动衰减。"},
        {"study_rate", "方向修正/动量学习率（(0, 1]，默认 0.3）。越大探索越强，越小越稳。"},
        {"smooth_rate", "陷入局部最优时内部点 Laplacian 平滑强度（(0, 1]，默认 0.7）。训练中曲线短暂跳变通常为触发平滑。"},
        {"disturb_gap", "评分权重脉冲扰动间隔（轮，1..1000，默认 100）。用于柔和跳出局部最优。"},
        {"disturb_index", "扰动时给单轮指标额外叠加的指数幅度（>= 0，默认 1；0 表示不扰动）。"},
        {"index1", "指标 1（length_cp_sq）：相邻控制点距离平方和。默认权重 2。"},
        {"index2", "指标 2（steer_value_sq）：前轮转角平方和，越大越压低转角峰值。默认权重 5。"},
        {"index3", "指标 3（steer_d1_sq）：前轮转角一阶差分平方和，抑制转角突变。默认权重 8。"},
        {"index4", "指标 4（steer_d2_sq）：前轮转角二阶差分平方和，抑制转角变化率突变。默认权重 5。"},
        {"index5", "指标 5（steer_d3_sq）：前轮转角三阶差分平方和，平滑冲击。默认权重 4。"},
        {"index6", "指标 6（dt_ps_sum）：凸轮推程一阶变化累计，推程平顺度。默认权重 5。"},
        {"index7", "指标 7（ddt_ps_sum）：凸轮推程二阶变化累计，抑制推程冲击。默认权重 5。"},
        {"index8", "指标 8（rho_sum）：理论凸轮轮廓曲率累计。默认权重 8。"},
        {"index9", "指标 9（len_virtual_sum）：实际凸轮轮廓弧长均匀度/长度。默认权重 5。"},
        {"index10", "指标 10（crossing）：实际凸轮自交/交叉点数，交叉为硬伤建议高权重。默认权重 10。"},
        {"index11", "指标 11（t_virtual）：实际凸轮相邻切向量转角累计。默认权重 5。"},
        {"index12", "指标 12（pressure_angle）：凸轮压力角综合量。默认权重 10。"},
    };
    return kHelp;
}

} // namespace cam::gui
