"""「③ 自走（前車）」分頁：這台車當前車，沿固定路線等速繞圈（不讓路），後車自己超車。

畫面由上到下：
    狀態      大字：現在在做什麼、為什麼停、該怎麼處理
              下面一排：車速、正在追的路線檔、定位、雙車通訊、前方距離
    操作      ① 自走程式（背景）啟動 / 停止　② 開始自走 / 停車　巡航速度
    進階設定  預設收起來：路線來源、對方離線時、安全停車條件、讓路（前車不讓路時不用開）、
              速度細節、底盤校正、詳細數值

這個分頁只「啟動 / 停止」car_lead 的 launch、送啟用訊號和設定，控制邏輯都在 car_lead 套件：
    ros2 launch car_lead lead.launch.py centerline_csv:=… waypoint_csv:=auto cruise_speed:=… …
        lead_bridge      /drive -> VESC（原本的 drive_to_vesc_bridge + 看門狗）
        pure_pursuit     car_control 原本的 Pure Pursuit（沒有改）
        lead_supervisor  啟用開關、安全檢查、速度策略

「開始自走」是持續訊號（/lead/enable，每 0.1 秒送一次）：按停車、按緊急停止、GUI 關掉或當掉、SSH 斷線，
車子都會在 0.5 秒內停下。
"""
import glob
import os

from PyQt5.QtCore import Qt
from PyQt5.QtGui import QFont, QFontMetrics
from PyQt5.QtWidgets import (
    QCheckBox, QComboBox, QDoubleSpinBox, QFileDialog, QFrame, QGridLayout, QGroupBox, QHBoxLayout, QLabel,
    QLineEdit, QMessageBox, QPushButton, QSizePolicy, QToolButton, QVBoxLayout, QWidget,
)

OK, WARN, BAD, GRAY, BLUE = '#2ecc71', '#f39c12', '#e74c3c', '#888', '#3498db'
# 大字狀態列的底色（白字；跟上方徽章同一組顏色）
BG = {'ok': '#1e8449', 'warn': '#b9770e', 'bad': '#922b21', 'idle': '#566573', 'blue': '#21618c'}

# (鍵, 標籤, 預設, 最小, 最大, 步進, 小數位, 單位, 說明)
CRUISE = ('cruise_speed', '巡航速度', 0.3, 0.0, 1.5, 0.05, 2, ' m/s',
          '前車的速度。前車不讓路、等速繞圈，後車（1.0 m/s）要在寬的那一段自己超完：'
          '後車超不超得過看當天的地圖和這個速度：後車啟動超車程式時會印出「前車 X m/s → 後車要 Y m/s」的表，太快後車只會跟車。'
          '（12/10 的地圖：0.40 以下超得過。）可以邊跑邊調，但超車時要保持等速。')
SPEED = [
    ('max_speed', '速度上限', 0.6, 0.1, 2.0, 0.05, 2, ' m/s',
     '硬上限，巡航速度不會超過它。'),
    ('accel', '起步加速', 0.3, 0.05, 2.0, 0.05, 2, ' m/s²', '起步、恢復巡航時每秒最多加多少速度。'),
    ('decel', '平順減速', 0.5, 0.1, 3.0, 0.05, 2, ' m/s²',
     '降速、平順停車時每秒最多減多少速度。後車是用這台的車速往前預測的，不要太大（建議 0.5）。'
     '安全停車（障礙、定位失效）不受這個限制，會立刻停。'),
    ('lookahead', '轉彎前視距離', 0.5, 0.2, 2.0, 0.05, 2, ' m',
     'Pure Pursuit 的前視距離。太小會左右擺，太大會切彎。'),
]
PEER = [
    ('peer_lost_speed', '降速時的速度', 0.3, 0.0, 1.0, 0.05, 2, ' m/s', '只有「對方離線時」選「降速繼續走」才用到。'),
    ('peer_recover_s', '通訊恢復後再等', 1.0, 0.0, 5.0, 0.5, 1, ' 秒', '連續正常這麼久才回到巡航（避免斷斷續續時速度抖動）。'),
]
YIELD = [
    ('yield_factor', '降到巡航的', 0.7, 0.3, 1.0, 0.05, 2, ' 倍', '對方超車中時，速度降到巡航速度的幾成。'),
    ('yield_min_speed', '最低降到', 0.25, 0.0, 1.0, 0.05, 2, ' m/s', '再怎麼降也不低於這個速度。'),
    ('yield_gap_behind', '對方在後方', 2.5, 0.5, 10.0, 0.5, 1, ' m 內才降速', '沿路線的距離。'),
    ('yield_gap_ahead', '對方超到前方', 1.0, 0.0, 5.0, 0.5, 1, ' m 內仍降速', '等對方回到中心線再恢復。'),
    ('yield_hold_s', '條件消失後再維持', 2.0, 0.0, 10.0, 0.5, 1, ' 秒', '避免速度來回切換。'),
]
SAFE = [
    ('front_stop_dist', '前方有東西就停', 0.45, 0.0, 2.0, 0.05, 2, ' m',
     '雷達正前方這個距離內有東西就立刻停車。0 = 不用雷達防撞。從雷達算起，不是從車頭：'
     '車頭在雷達前方約 0.32 m，所以要比 0.32 大（0.30 的話東西已經碰到車頭了才會停）。'),
    ('corridor_margin', '路線走廊：車身外多看', 0.08, 0.0, 0.3, 0.01, 2, ' m',
     '雷達防撞看的是「車子接下來沿路線會掃過的範圍」，車身兩側各多看這麼寬。並排的後車、彎道的牆不在範圍內不會停。\n'
     '前車自己繞圈就一直顯示「正前方有障礙（路線上）」= 路線離牆太近，把這個調小（或取消下面的勾）。'),
    ('front_half_angle_deg', '正前方扇形範圍（不用走廊時）', 12.0, 3.0, 45.0, 1.0, 0, ' °（左右各）',
     '沒有勾「沿路線的走廊」、或還沒有路線 / 定位時用的舊方法：只看正前方這個角度內。'),
    ('max_offtrack', '離路線超過就停', 0.5, 0.0, 2.0, 0.05, 2, ' m', '0 = 不檢查。'),
    ('heading_max_deg', '車頭方向差超過就停', 100.0, 0.0, 180.0, 5.0, 0, ' °',
     '車頭跟路線方向差超過就停車（車子放反了）。0 = 不檢查。'),
    ('pose_max_age', '定位多久沒更新就停', 0.3, 0.1, 2.0, 0.05, 2, ' 秒', ''),
    ('pose_jump_m', '定位一次跳超過就暫停', 0.3, 0.0, 3.0, 0.05, 2, ' m',
     '定位一次跳超過這麼遠（重定位、認錯位置）就停車 2 秒再走。0 = 不檢查。'),
    ('pose_stuck_s', '定位卡住多久就鎖住', 0.5, 0.0, 5.0, 0.1, 1, ' 秒',
     '馬達在轉、定位位置卻不動超過這麼久就停車並鎖住（按停車再開始才解除）。0 = 不檢查。'),
]
CHASSIS = [
    ('max_erpm', 'ERPM 上限', 6000.0, 500.0, 30000.0, 500.0, 0, '', '送給 VESC 的轉速上限。'),
    ('servo_left', '舵機 最左', 0.15, 0.0, 1.0, 0.005, 3, '', ''),
    ('servo_center', '舵機 中位', 0.50, 0.0, 1.0, 0.005, 3, '', '直走會偏的話調這個。'),
    ('servo_right', '舵機 最右', 0.85, 0.0, 1.0, 0.005, 3, '', ''),
    ('max_steering', '最大轉角', 0.42, 0.1, 0.8, 0.01, 2, ' rad', 'Pure Pursuit 和橋接用同一個值。'),
    ('wheelbase', '軸距', 0.33, 0.1, 1.0, 0.01, 2, ' m', ''),
    ('drive_timeout', '看門狗', 0.25, 0.1, 2.0, 0.05, 2, ' 秒', '橋接超過這麼久沒收到指令就送停車。'),
]
ALL_SPECS = [CRUISE] + SPEED + PEER + YIELD + SAFE + CHASSIS
# 可以邊跑邊改（/lead/config）；其他的要重新啟動自走程式
LIVE = {'cruise_speed', 'accel', 'decel', 'yield_factor', 'yield_min_speed', 'yield_gap_behind',
        'yield_gap_ahead', 'yield_hold_s', 'peer_lost_speed', 'peer_recover_s', 'front_stop_dist',
        'max_offtrack', 'corridor_margin'}
LIVE_FLAGS = ('yield_enable', 'yield_on_request', 'peer_lost_mode')     # 也是即時的開關 / 選項
LOST_MODES = [('stop', '平順停車（雙車測試用）'), ('slow', '降速繼續走'), ('ignore', '不管（單車測試用）')]
ROUTE_MODES = [('auto', '自動：有後車匯出的超車路線就用它（建議）'), ('center', '一律用原本的中心線（後車不會超車）')]
PEER_STATE_ZH = {0: '巡航', 1: '跟車 / 準備超車', 2: '讓路', 3: '超車中', 4: '超車完成，回正', 255: '停止'}
OVERTAKE_SUFFIX = '_overtake.csv'       # <地圖>_centerline.csv -> <地圖>_centerline_overtake.csv（同 lead.launch.py）
ROUTE_LOG = '[car_lead] Pure Pursuit 路線：'      # lead.launch.py 啟動時印的那一行
BTN_OFF = 'font-size: 18px; font-weight: bold; padding: 12px;'
BTN_ON = BTN_OFF + ' background: #1e8449; color: white;'

# lead_supervisor 停車原因（reason 的開頭）-> (大字標題, 怎麼處理, 底色)
BLOCK_HINTS = [
    ('定位失效', '停車：定位失效',
     '定位沒有更新。看「① 啟動與定位」的定位是不是綠的，必要時重新「自動找位置」。定位恢復後會自己再走。', 'bad'),
    ('定位跳動', '暫停：定位跳動',
     '定位一次跳太遠（重定位或認錯位置），停 2 秒後會自己再走。一直出現就按停車、重新找位置。', 'warn'),
    ('定位卡住', '鎖住：定位卡住',
     '馬達在轉但定位沒有動。重新找位置後，按「停車」再按「開始自走」才會解除。', 'bad'),
    ('Pure Pursuit', '停車：路線追蹤沒有輸出',
     '路線檔有載入嗎？車頭有朝行進方向（順時針）嗎？看下方記錄的「自走程式」訊息。', 'bad'),
    ('車頭方向', '停車：車頭方向不對', '車子放反或歪太多：把車頭轉成順時針方向。', 'bad'),
    ('偏離中心線', '停車：偏離路線', '離路線太遠：把車子放回路線上。', 'bad'),
    ('雷達沒有資料', '停車：雷達沒有資料', '看上方「雷達」徽章；感測器要開著。', 'bad'),
    ('正前方', '停車：前方有障礙', '移開障礙物，淨空 1 秒後會自己再走。', 'warn'),
    ('車子在倒退', '鎖住：車子在倒退',
     'ERPM 換算值的正負號反了：到「② 雙車通訊」改成相反的正負號，停止再啟動自走程式。', 'bad'),
]
# 對方離線時（peer_stop / peer_slow）的原因
PEER_HINTS = {
    '對方離線': ('後車離線', '收不到後車的資料：看「② 雙車通訊」。通訊恢復約 1 秒後會自己再走。'),
    '兩台的地圖不一樣': ('兩台地圖不一樣', '兩台要用同一份 .pbstream：到「② 雙車通訊」確認地圖。'),
    '通訊剛恢復，確認中': ('通訊剛恢復', '確認通訊穩定（約 1 秒）後會自己再走。'),
}


def colored(text, color, bold=False):
    return f'<span style="color:{color};{"font-weight:bold;" if bold else ""}">{text}</span>'


def overtake_route(centerline_csv):
    """後車匯出的前車固定路線：<中心線>_overtake.csv。
    沒有的話，同一張地圖只有「一條」別的 …_centerline*_overtake.csv（後車的超車資產是另一個方向）就用那一條。"""
    if not centerline_csv.endswith('.csv'):
        return None
    base = centerline_csv[:-len('.csv')]
    if os.path.isfile(base + OVERTAKE_SUFFIX):
        return base + OVERTAKE_SUFFIX
    stem = base.rsplit('_centerline', 1)[0]
    others = sorted(glob.glob(glob.escape(stem) + '_centerline*' + OVERTAKE_SUFFIX))
    return others[0] if len(others) == 1 else None


def route_for(centerline, mode='auto'):
    """Pure Pursuit 實際會追哪一條線：跟 lead.launch.py 的 pick_waypoints 同一個規則。"""
    if mode == 'center' or not centerline:
        return centerline
    return overtake_route(centerline) or centerline


def is_overtake_route(path):
    # 反方向的地圖資產匯出的是 <地圖>_centerline_reversed_overtake.csv，所以只看結尾
    return bool(path) and os.path.basename(path).endswith(OVERTAKE_SUFFIX)


def explain(st, on=False):
    """/lead/status -> (大字標題, 說明, 底色鍵)。st 是 None 時由呼叫的人處理。"""
    mode, reason = st.get('mode'), st.get('reason') or ''
    if mode == 'blocked':
        for prefix, head, hint, color in BLOCK_HINTS:
            if reason.startswith(prefix):
                return head, f'{reason}<br>{hint}', color
        return '停車（安全）', reason, 'bad'
    if mode in ('peer_stop', 'peer_slow'):
        head, hint = PEER_HINTS.get(reason, (reason or '對方離線', ''))
        verb = '停車' if mode == 'peer_stop' else '降速'
        if reason == '通訊剛恢復，確認中':
            verb = '等待' if mode == 'peer_stop' else '降速'
        tail = '（「對方離線時」設定為平順停車）' if mode == 'peer_stop' else '（「對方離線時」設定為降速繼續走）'
        return f'{verb}：{head}', f'{hint}{tail}', 'warn'
    if mode == 'yield':
        return '讓路降速中', '後車超車中，暫時降速。（讓路是在「進階設定」開的；前車不讓路時應該關掉）', 'blue'
    if mode == 'cruise':
        return '巡航中', f'沿路線等速繞圈，目標 {st.get("cruise_speed", 0):.2f} m/s。', 'ok'
    if on:
        return '啟用中…', '等自走程式回應。', 'idle'
    return '待命（車子不會動）', '', 'idle'


class LeadTab(QWidget):
    def __init__(self, console):
        super().__init__()
        self.con = console
        self.cfg = console.cfg
        self.on = False                # 「開始自走」開關
        self.dirty = True              # 即時設定有變，要重送 /lead/config
        self.spins = {}
        self.started = {}              # 啟動自走程式時的參數（用來提醒哪些改了還沒生效）
        self.started_route = ''        # 啟動時算出來的路線檔
        self.route_confirmed = ''      # 自走程式自己印出來的路線檔（最準）
        self._build()

    # ================================================================ 畫面
    def _spin(self, grid, row, col, spec):
        key, label, default, lo, hi, step, dec, suffix, tip = spec
        s = QDoubleSpinBox()
        s.setRange(lo, hi)
        s.setSingleStep(step)
        s.setDecimals(dec)
        s.setSuffix(suffix)
        try:
            s.setValue(float(self.cfg.value(f'lead/{key}', default)))
        except (TypeError, ValueError):
            s.setValue(default)
        lab = QLabel(label if key in LIVE else label + ' ＊')
        if key not in LIVE:
            tip = (tip + '\n' if tip else '') + '＊ 改了要停止再啟動自走程式才生效。'
        for w in (lab, s):
            w.setToolTip(tip)
        s.valueChanged.connect(lambda _v, k=key: self._changed(k))
        grid.addWidget(lab, row, col)
        grid.addWidget(s, row, col + 1)
        self.spins[key] = s
        return lab, s

    def _spin_group(self, title, specs, cols=2):
        g = QGroupBox(title)
        grid = QGridLayout(g)
        for i, spec in enumerate(specs):
            self._spin(grid, i // cols, (i % cols) * 2, spec)
        for c in range(cols):
            grid.setColumnStretch(c * 2 + 1, 1)
        return g, grid

    def _check(self, key, text, default, tip=''):
        c = QCheckBox(text)
        c.setChecked(str(self.cfg.value(f'lead/{key}', default)).lower() in ('true', '1'))
        c.setToolTip(tip)
        c.stateChanged.connect(lambda _s, k=key: self._changed(k))
        return c

    def _combo(self, key, items, default, tip=''):
        c = QComboBox()
        for k, name in items:
            c.addItem(name, k)
        c.setCurrentIndex(max(0, c.findData(self.cfg.value(f'lead/{key}', default))))
        c.setToolTip(tip)
        c.currentIndexChanged.connect(lambda _i, k=key: self._changed(k))
        return c

    def _build(self):
        v = QVBoxLayout(self)
        v.addWidget(self._build_status())
        v.addWidget(self._build_controls())

        self.btn_adv = QToolButton()
        self.btn_adv.setText('進階設定（平常不用動）')
        self.btn_adv.setCheckable(True)
        self.btn_adv.setToolButtonStyle(Qt.ToolButtonTextBesideIcon)
        self.btn_adv.setArrowType(Qt.RightArrow)
        self.btn_adv.setStyleSheet('QToolButton { border: none; font-size: 14px; font-weight: bold; padding: 4px; }')
        self.btn_adv.toggled.connect(self._toggle_adv)
        v.addWidget(self.btn_adv)
        self.adv = self._build_advanced()
        self.adv.setVisible(False)
        v.addWidget(self.adv)
        v.addStretch(1)
        self.refresh_centerline()
        self._style()

    def _build_status(self):
        box = QWidget()
        v = QVBoxLayout(box)
        v.setContentsMargins(0, 0, 0, 0)
        self.banner = QFrame()
        self.banner.setObjectName('banner')
        bl = QVBoxLayout(self.banner)
        bl.setContentsMargins(14, 10, 14, 10)
        self.lbl_head = QLabel('—')
        self.lbl_head.setStyleSheet('font-size: 24px; font-weight: bold; color: white;')
        self.lbl_detail = QLabel('')
        self.lbl_detail.setWordWrap(True)
        self.lbl_detail.setTextFormat(Qt.RichText)
        self.lbl_detail.setStyleSheet('font-size: 14px; color: white;')
        f = QFont(self.lbl_detail.font())
        f.setPixelSize(14)
        self.lbl_detail.setMinimumHeight(2 * QFontMetrics(f).lineSpacing())   # 固定留兩行，狀態變了版面不會跳
        bl.addWidget(self.lbl_head)
        bl.addWidget(self.lbl_detail)
        v.addWidget(self.banner)

        info = QWidget()
        info.setStyleSheet('QLabel { font-size: 15px; }')
        il = QVBoxLayout(info)
        il.setContentsMargins(4, 4, 4, 0)
        grid = self.con._grid(il, [('speed', '實測車速'), ('route', '路線檔'), ('pose', '定位'),
                                   ('peer', '雙車通訊'), ('front', '前方')])
        for lab in grid.values():
            # 不自動換行（換行的 RichText 在捲動區裡高度會算錯、字被切掉）；太長時右邊截掉，不撐寬整個分頁
            lab.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        self.st = dict(grid, mode=self.lbl_head)
        self.lbl_notes = QLabel('')
        self.lbl_notes.setWordWrap(True)
        self.lbl_notes.setTextFormat(Qt.RichText)
        il.addWidget(self.lbl_notes)
        v.addWidget(info)
        return box

    def _build_controls(self):
        g = QGroupBox('操作')
        gl = QVBoxLayout(g)
        h = QHBoxLayout()
        h.addWidget(QLabel('①'))
        h.addWidget(self.con._row('lead', self.start, 'ros2 launch car_lead lead.launch.py …'), 1)
        gl.addLayout(h)
        h = QHBoxLayout()
        h.addWidget(QLabel('②'))
        self.btn = QPushButton('開始自走（車子會動）')
        self.btn.setCheckable(True)
        self.btn.setStyleSheet(BTN_OFF)
        self.btn.toggled.connect(self.set_on)
        h.addWidget(self.btn, 1)
        gl.addLayout(h)

        h = QHBoxLayout()
        grid = QGridLayout()
        lab, s = self._spin(grid, 0, 0, CRUISE)
        lab.setStyleSheet('font-size: 16px; font-weight: bold;')
        s.setStyleSheet('font-size: 16px; font-weight: bold;')
        s.setMinimumWidth(130)
        h.addLayout(grid)
        h.addWidget(self.con._note('可以邊跑邊調。太快後車只會跟車：上限看當天地圖（後車啟動超車程式時會印出速度表）。'), 1)
        gl.addLayout(h)

        self.lbl_pending = QLabel('')
        self.lbl_pending.setWordWrap(True)
        self.lbl_pending.setTextFormat(Qt.RichText)
        gl.addWidget(self.lbl_pending)
        gl.addWidget(self.con._note(
            '順序：「① 啟動與定位」選地圖、定位變綠 → 這裡 ① 啟動自走程式 → 上面沒有紅色 → ② 開始自走。'
            '要停：再按一次 ②，或右上角「緊急停止」。換地圖、改了標 ＊ 的設定後，要停止再啟動 ①。'))
        return g

    def _build_advanced(self):
        w = QWidget()
        v = QVBoxLayout(w)
        v.setContentsMargins(0, 0, 0, 0)

        # ---- 路線
        g = QGroupBox('路線')
        gl = QVBoxLayout(g)
        h = QHBoxLayout()
        h.addWidget(QLabel('路線來源 ＊'))
        self.route_mode = self._combo(
            'waypoint_csv', ROUTE_MODES, 'auto',
            '自動：地圖中心線旁邊有 <地圖>_centerline_overtake.csv（後車匯出、隨地圖包傳過來）就追它，沒有就追中心線。\n'
            '前車沒有走這條路線時，後車不會超車。')
        h.addWidget(self.route_mode, 1)
        gl.addLayout(h)
        self.chk_map_cl = QCheckBox('用地圖附的中心線（建議：跟雙車通訊同一條）＊')
        self.chk_map_cl.setChecked(str(self.cfg.value('lead/use_map_centerline', 'true')).lower() == 'true')
        self.chk_map_cl.stateChanged.connect(self.refresh_centerline)
        gl.addWidget(self.chk_map_cl)
        h = QHBoxLayout()
        self.csv = QLineEdit(self.cfg.value('lead/centerline_csv', ''))
        self.csv.setPlaceholderText('中心線 CSV（x,y）')
        self.csv.editingFinished.connect(self._show_pending)
        self.btn_csv = QPushButton('瀏覽')
        self.btn_csv.clicked.connect(self.browse_csv)
        h.addWidget(self.csv, 1)
        h.addWidget(self.btn_csv)
        gl.addLayout(h)
        v.addWidget(g)

        # ---- 對方離線
        g, grid = self._spin_group('對方（後車）離線、或兩台地圖不一樣時', PEER)
        r = grid.rowCount()
        grid.addWidget(QLabel('前車要'), r, 0)
        self.lost = self._combo('peer_lost_mode', LOST_MODES, 'stop',
                                '雙車測試一定要選「平順停車」：後車 0.5 秒沒收到這台的資料也會停。\n'
                                '單車先確認自走正常時選「不管」。')
        grid.addWidget(self.lost, r, 1, 1, 3)
        v.addWidget(g)

        # ---- 安全
        g, grid = self._spin_group('安全停車條件（符合任一條件就立刻停車）', SAFE, cols=1)
        r = grid.rowCount()
        self.chk_reverse = self._check('reverse_guard', '偵測到車子倒退就停車並鎖住 ＊', 'true',
                                       '指令往前、定位卻顯示在倒退 = ERPM 換算值的正負號反了。')
        grid.addWidget(self.chk_reverse, r, 0, 1, 2)
        self.chk_corridor = self._check('front_corridor', '雷達防撞看「沿路線的走廊」（建議）＊', 'true',
                                        '勾：停在路線上或路線旁邊的東西都會擋下來（例如後車故障停在賽道上）。\n'
                                        '不勾：只看正前方的扇形（舊方法）。')
        grid.addWidget(self.chk_corridor, r + 1, 0, 1, 2)
        v.addWidget(g)

        # ---- 讓路
        g, grid = self._spin_group('讓路降速（前車不讓路時不用開）', YIELD)
        r = grid.rowCount()
        self.chk_yield = self._check('yield_enable', '後車超車中時降速讓路', 'false',
                                     '現在的做法是前車不讓路、等速繞圈，由後車自己超：不要勾。\n'
                                     '勾了只會降速，不會橫向讓開。')
        self.chk_request = self._check('yield_on_request', '後車跟車（準備超車）時就先降速', 'false',
                                       '要先勾「後車超車中時降速讓路」才有作用。')
        grid.addWidget(self.chk_yield, r, 0, 1, 4)
        grid.addWidget(self.chk_request, r + 1, 0, 1, 4)
        v.addWidget(g)

        # ---- 速度細節
        g, _ = self._spin_group('速度細節', SPEED)
        v.addWidget(g)

        # ---- 底盤
        g, grid = self._spin_group('底盤校正（這台車的值；全部要停止再啟動自走程式才生效）', CHASSIS)
        r = grid.rowCount()
        self.chk_invert = self._check('invert_steering', '轉向左右相反 ＊', 'false', '架高測試時前輪打的方向反了就勾。')
        self.lbl_gain = QLabel('')
        self.lbl_gain.setTextFormat(Qt.RichText)
        self.lbl_gain.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        grid.addWidget(self.chk_invert, r, 0, 1, 4)
        grid.addWidget(self.lbl_gain, r + 1, 0, 1, 4)
        v.addWidget(g)

        # ---- 詳細數值
        g = QGroupBox('詳細數值（除錯用）')
        gl = QVBoxLayout(g)
        self.dbg = self.con._grid(gl, [('cmd', '送出的指令'), ('meas', '車速來源'), ('track', '路線位置')])
        for lab in self.dbg.values():
            lab.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        v.addWidget(g)
        return w

    def _toggle_adv(self, open_):
        self.adv.setVisible(open_)
        self.btn_adv.setArrowType(Qt.DownArrow if open_ else Qt.RightArrow)

    # ================================================================ 參數
    def _changed(self, key):
        if key in LIVE or key in LIVE_FLAGS:
            self.dirty = True
        self._show_pending()

    def centerline(self):
        if self.chk_map_cl.isChecked():
            m = self.con.map_info
            return (m or {}).get('centerline') or ''
        return os.path.expanduser(self.csv.text().strip())

    def refresh_centerline(self, *_):
        """地圖換了、或切換「用地圖附的中心線」時更新顯示。"""
        use_map = self.chk_map_cl.isChecked()
        self.csv.setReadOnly(use_map)
        self.btn_csv.setEnabled(not use_map)
        if use_map:
            self.csv.setText(self.centerline() or '（這份地圖沒有附中心線）')
        self._show_pending()
        self._show_route()

    def browse_csv(self):
        start = os.path.dirname(self.csv.text()) or os.path.expanduser('~/maps')
        p, _ = QFileDialog.getOpenFileName(self, '選中心線', start, 'CSV (*.csv)')
        if p:
            self.csv.setText(p)
            self._show_pending()
            self._show_route()

    def values(self):
        """啟動自走程式時傳給 lead.launch.py 的參數（鍵 = launch 參數名稱）。"""
        d = {k: round(s.value(), 4) for k, s in self.spins.items()}
        d.update(yield_enable=self.chk_yield.isChecked(), yield_on_request=self.chk_request.isChecked(),
                 reverse_guard=self.chk_reverse.isChecked(), invert_steering=self.chk_invert.isChecked(),
                 front_corridor=self.chk_corridor.isChecked(),
                 peer_lost_mode=self.lost.currentData(), centerline_csv=self.centerline(),
                 waypoint_csv=self.route_mode.currentData())
        return d

    def live_config(self):
        d = self.values()
        out = {k: d[k] for k in LIVE}
        out.update({k: d[k] for k in LIVE_FLAGS})
        out['cruise_speed'] = min(out['cruise_speed'], self.started.get('max_speed', d['max_speed']))
        return out

    def save(self):
        for k, val in self.values().items():
            self.cfg.setValue(f'lead/{k}', 'true' if val is True else 'false' if val is False else val)
        self.cfg.setValue('lead/use_map_centerline', 'true' if self.chk_map_cl.isChecked() else 'false')

    def _running(self):
        return self.con.pm.is_running('lead')

    def _show_pending(self):
        """提醒：哪些參數改了但要重新啟動自走程式才生效。"""
        if not self.started or not self._running():
            self.lbl_pending.setText('')
            return
        now = dict(self.values(), speed_to_erpm_gain=self.con.gain_value(quiet=True))
        names = {s[0]: s[1] for s in ALL_SPECS}
        names.update(reverse_guard='倒退偵測', invert_steering='轉向左右相反', centerline_csv='中心線 / 地圖',
                     front_corridor='雷達防撞看走廊',
                     waypoint_csv='路線來源', speed_to_erpm_gain='ERPM 換算值')
        diff = [names.get(k, k) for k, val in now.items()
                if k not in LIVE and k not in LIVE_FLAGS and self.started.get(k) != val]
        self.lbl_pending.setText(colored(
            f'還沒生效（要停止再啟動 ① 自走程式）：{"、".join(diff)}', WARN, True) if diff else '')

    def _notes(self):
        """進階設定裡跟平常不一樣、現場要知道的設定。"""
        d = self.values()
        out = []
        if d['yield_enable']:
            out.append('讓路降速是開的（前車不讓路時應該關掉）')
        if d['peer_lost_mode'] != 'stop':
            out.append(f'對方離線時：{dict(LOST_MODES)[d["peer_lost_mode"]]}')
        if d['front_stop_dist'] <= 0:
            out.append('雷達防撞關掉了')
        elif not d['front_corridor']:
            out.append('雷達防撞只看正前方扇形（路線旁邊停著的車擋不住）')
        off = [name for key, name in (('max_offtrack', '偏離路線'), ('heading_max_deg', '車頭方向'),
                                      ('pose_jump_m', '定位跳動'), ('pose_stuck_s', '定位卡住'))
               if d[key] <= 0]
        if not d['reverse_guard']:
            off.append('倒退')
        if off:
            out.append(f'不檢查：{"、".join(off)}')
        return out

    # ================================================================ 路線
    def route(self):
        """(路線檔, 是否為自走程式自己回報的)。程式在跑時以啟動時的為準，沒在跑時是「啟動後會用」的。"""
        if self._running() and self.started:
            if self.route_confirmed:
                return self.route_confirmed, True
            return self.started_route, False
        return route_for(self.centerline(), self.route_mode.currentData()), False

    def _show_route(self):
        lab = self.st['route']
        path, confirmed = self.route()
        running = self._running() and self.started
        if not path:
            lab.setText(colored('沒有路線檔（地圖沒有附中心線）', BAD, True))
            lab.setToolTip('')
            return
        name = os.path.basename(path)
        txt = '' if running else colored('啟動後會用 ', GRAY)
        txt += f'<b>{name}</b>　'
        if is_overtake_route(path):
            txt += colored('✔ 後車超車用路線', OK, True)
        else:
            txt += colored('⚠ 後車不會超車', BAD, True) + '<br>'
            if self.route_mode.currentData() == 'center':
                txt += colored('進階設定選了「一律用原本的中心線」', GRAY)
            else:
                txt += colored('不是 …_centerline_overtake.csv：地圖包裡沒有超車路線，請後車重新「傳地圖」', GRAY)
        lab.setText(txt)
        lab.setToolTip(path + ('\n（自走程式回報）' if confirmed else ''))

    def on_output(self, line):
        """自走程式的輸出（main.py 轉過來）：抓 launch 印的實際路線檔。"""
        i = line.find(ROUTE_LOG)
        if i >= 0:
            self.route_confirmed = line[i + len(ROUTE_LOG):].split('（')[0].strip()
            self._show_route()

    # ================================================================ 啟動 / 啟用
    def start(self):
        con = self.con
        if self._running():
            return
        d = self.values()
        gain = con.gain_value()
        if gain is None:
            return
        csv = d['centerline_csv']
        if not csv or not os.path.isfile(csv):
            QMessageBox.warning(self, '沒有路線', '找不到中心線 CSV。\n'
                                '到「① 啟動與定位」選一份有中心線的地圖（後車傳來的地圖包裡有），'
                                '或在「進階設定 → 路線」自己指定。')
            return
        if not d['servo_left'] < d['servo_center'] < d['servo_right']:
            QMessageBox.warning(self, '舵機參數', '舵機參數要符合：最左 < 中位 < 最右。')
            return
        if d['cruise_speed'] > d['max_speed']:
            self.spins['cruise_speed'].setValue(d['max_speed'])
            d = self.values()
        names = con.ros.node_names()
        if 'pure_pursuit' in names:
            QMessageBox.warning(self, 'Pure Pursuit 已經在跑',
                                '別的終端已經開了 pure_pursuit。先把它停掉（Ctrl+C），不然會有兩個程式同時控制車子。')
            return
        start_bridge = True
        if 'drive_to_vesc_bridge' in names:
            if not con._ask('別的終端已經開了 drive_to_vesc_bridge。\n'
                            '按 Yes：沿用它（它沒有看門狗，底盤參數以它的為準）。\n'
                            '按 No：取消，先把它停掉再啟動（建議）。'):
                return
            start_bridge = False
        others = [n for n in con.ros.cmd_publishers() if n != 'drive_to_vesc_bridge']
        if others and not con._ask(f'{", ".join(others)} 正在發馬達指令（搖桿？）。\n'
                                   '它會跟自走搶馬達，建議先停掉。還是要啟動嗎？'):
            return
        if con.map_info and csv != con.map_info.get('centerline'):
            con.log('gui', '⚠ 自走用的中心線跟地圖附的不是同一條：送給對方的賽道進度 / 橫向偏移會對不上')
        route = route_for(csv, d['waypoint_csv'])
        con.log('gui', f'自走路線：{route}' + ('' if is_overtake_route(route) else
                                              '　⚠ 不是 …_centerline_overtake.csv：後車不會超車'))
        self.save()
        self.started = dict(d, speed_to_erpm_gain=gain)
        self.started_route, self.route_confirmed = route, ''
        args = dict(self.started, start_bridge=start_bridge)
        cmd = ['ros2', 'launch', 'car_lead', 'lead.launch.py']
        for k, val in args.items():
            cmd.append(f'{k}:={"true" if val is True else "false" if val is False else val}')
        con.used_map['lead'] = con.map_path()
        self.dirty = True
        if con.start('lead', cmd):
            con.log('gui', '自走程式啟動中。上面的狀態變成「待命」、沒有紅色後，再按「② 開始自走」。')
        self._show_pending()
        self._show_route()
        self._style()

    def set_on(self, on):
        if on and not self.on:
            if not self._running():
                QMessageBox.warning(self, '還沒啟動', '先按 ① 啟動自走程式。')
                return self._uncheck()
            st = self.con.ros.latest('/lead/status', 1.0)
            if st is None:
                QMessageBox.warning(self, '還沒準備好', '自走程式還沒回報狀態，等幾秒再試。')
                return self._uncheck()
            d = self.values()
            lost = dict(LOST_MODES)[d['peer_lost_mode']]
            path, _ = self.route()
            warn = '' if is_overtake_route(path) else '\n⚠ 走的不是後車匯出的超車路線：後車不會超車。\n'
            extra = '\n'.join(f'• {n}' for n in self._notes())
            if not self.con._ask(
                    f'車子會沿 {os.path.basename(path) or "路線"} 自己開，巡航 {d["cruise_speed"]:.2f} m/s。\n{warn}\n'
                    f'• 車頭朝行進方向（順時針），前方淨空\n'
                    f'• 對方離線時：{lost}\n'
                    + (extra + '\n' if extra else '') +
                    '• 隨時可以再按一次按鈕或「緊急停止」停車\n\n確定開始？'):
                return self._uncheck()
            self.on = True
            self.dirty = True
            self.con.log('gui', '自走 開始')
        elif not on and self.on:
            self.force_off('按了停車')
        self._style()

    def _uncheck(self):
        self.btn.blockSignals(True)
        self.btn.setChecked(False)
        self.btn.blockSignals(False)
        self._style()

    def _style(self):
        running = self._running()
        if self.on:
            self.btn.setText('自走中 — 按這裡停車')
        elif running:
            self.btn.setText('開始自走（車子會動）')
        else:
            self.btn.setText('開始自走（先按 ① 啟動自走程式）')
        self.btn.setEnabled(running or self.on)
        self.btn.setStyleSheet(BTN_ON if self.on else BTN_OFF)

    def force_off(self, why=''):
        """停用自走（緊急停止、程式停了、關視窗時也會呼叫）。"""
        was = self.on
        self.on = False
        for _ in range(3):
            self.con.ros.lead_enable(False)
        self._uncheck()
        if was:
            self.con.log('gui', f'自走 停車{"（" + why + "）" if why else ""}')

    # ================================================================ 定時更新
    def tick(self, n):
        """每 0.1 秒：送啟用訊號和設定。"""
        running = self._running()
        if self.on:
            if running:
                self.con.ros.lead_enable(True)
            else:
                self.force_off('自走程式停了')
        if running and (self.dirty or n % 20 == 0):
            self.con.ros.lead_config(self.live_config())
            self.dirty = False

    def _banner(self, head, detail, color):
        self.lbl_head.setText(head)
        self.lbl_detail.setText(detail)
        self.banner.setStyleSheet(f'QFrame#banner {{ background: {BG[color]}; border-radius: 8px; }}')

    def _precheck(self, st):
        """待命時：現在按「開始自走」會不會馬上被擋下來。"""
        d = self.values()
        lim = self.started.get('pose_max_age', d['pose_max_age'])
        out = []
        age = st.get('pose_age')
        if age is None or not -0.1 < age < lim:
            out.append('定位不正常')
        if not st.get('drive_fresh'):
            out.append('路線追蹤（Pure Pursuit）沒有輸出')
        hd, hmax = st.get('heading_err_deg'), self.started.get('heading_max_deg', d['heading_max_deg'])
        if hd is not None and hmax > 0 and abs(hd) > hmax:
            out.append(f'車頭方向差 {abs(hd)}°（放反了？）')
        dd = st.get('d')
        if dd is not None and d['max_offtrack'] > 0 and abs(dd) > d['max_offtrack']:
            out.append(f'離路線 {abs(dd):.2f} m')
        f = st.get('front')
        if f is not None and f < d['front_stop_dist']:
            out.append(f'前方 {f:.2f} m 有東西')
        if d['peer_lost_mode'] == 'stop' and not st.get('peer_alive'):
            out.append('後車離線（會原地停著等）')
        elif d['peer_lost_mode'] == 'stop' and st.get('map_match') is False:
            out.append('兩台地圖不一樣（會原地停著等）')
        return out

    def update_status(self, st):
        """每 0.5 秒：顯示 /lead/status。"""
        gain = self.con.gain_value(quiet=True)
        self.lbl_gain.setText(f'ERPM 換算值 ＊：{gain if gain is not None else colored("沒填", BAD)}'
                              '（在「② 雙車通訊」改，兩邊共用）')
        self._show_pending()
        self._show_route()
        self._style()
        notes = self._notes()
        self.lbl_notes.setText(colored('進階設定有改：' + '；'.join(notes), WARN, True) if notes else '')
        S, D = self.st, self.dbg
        if st is None:
            for k in ('speed', 'pose', 'peer', 'front'):
                S[k].setText('—')
            for lab in D.values():
                lab.setText('—')
            if not self._running():
                self._banner('自走程式沒開', '先按下方 ① 的「啟動」，再按 ②「開始自走」。', 'idle')
            else:
                self._banner('自走程式啟動中…', '等它回報狀態（幾秒鐘）。', 'idle')
            return

        head, detail, color = explain(st, self.on)
        if st.get('mode') == 'idle' and not self.on:
            problems = self._precheck(st)
            detail = (colored('現在開始會馬上停：', '#ffe08a', True) + '、'.join(problems)) if problems \
                else '準備好了，按 ②「開始自走」。'
        self._banner(head, detail, color)

        # 車速
        vm, vt, cmd = st.get('v_meas'), st.get('v_tf'), st.get('cmd_speed', 0)
        if vm is None and vt is None:
            txt = colored('沒有資料（VESC 有開嗎？）', GRAY)
        else:
            v_ = vm if vm is not None else vt
            txt = f'<b>{v_:+.2f} m/s</b>' + colored('（定位估計）' if vm is None else '', GRAY)
            txt += colored(f'　目標 {cmd:.2f} m/s', GRAY)
            if vm is not None and vm < -0.05 and cmd >= 0:
                txt += '　' + colored('車速是負的：換算值正負號反了，後車會把這台當成靜止', BAD, True)
        S['speed'].setText(txt)

        # 定位
        age, dd, mode, reason = st.get('pose_age'), st.get('d'), st.get('mode'), st.get('reason') or ''
        lim = self.started.get('pose_max_age', self.spins['pose_max_age'].value())
        if mode == 'blocked' and reason.startswith('定位卡住'):
            txt = colored('卡住（馬達在轉，定位沒動）', BAD, True)
        elif mode == 'blocked' and reason.startswith('定位跳動'):
            txt = colored('跳動（停 2 秒再走）', WARN, True)
        elif age is None:
            txt = colored('失效（沒有 map→base_link：看「① 啟動與定位」）', BAD, True)
        elif not -0.1 < age < lim:
            txt = colored(f'太舊（{age:.2f} 秒前）', BAD, True)
        else:
            txt = colored('正常', OK, True)
        if dd is not None:
            dc = OK if abs(dd) <= 0.05 else (WARN if abs(dd) <= 0.15 else BAD)
            txt += '　離路線 ' + colored(f'{dd * 100:+.0f} cm', dc, True) + colored('（後車希望 5 cm 內）', GRAY)
        S['pose'].setText(txt)

        # 雙車通訊
        lost = dict(LOST_MODES).get(self.lost.currentData(), '')
        if not st.get('peer_alive'):
            txt = colored('離線', WARN, True) + colored(f'　對方離線時：{lost}', GRAY)
        elif st.get('map_match') is False:
            txt = colored('已連上，但兩台地圖不一樣', BAD, True)
        else:
            ps, gap = st.get('peer_state'), st.get('gap')
            txt = colored('已連上', OK, True) + '　後車：' + colored(PEER_STATE_ZH.get(ps, str(ps)),
                                                                   BLUE if ps == 3 else OK, True)
            if gap is not None:
                txt += f'，在{"前" if gap >= 0 else "後"}方 {abs(gap):.2f} m'
        S['peer'].setText(txt)

        # 前方
        f, stop = st.get('front'), self.spins['front_stop_dist'].value()
        if stop <= 0:
            S['front'].setText(colored('雷達防撞關掉了', WARN, True))
        elif f is None:
            S['front'].setText(colored('範圍內沒有東西（或沒有雷達資料）', GRAY))
        else:
            S['front'].setText(colored(f'{f:.2f} m', BAD if f < stop else (WARN if f < 2 * stop else OK), True)
                               + colored(f'（{stop:.2f} m 內會停）', GRAY))

        # 詳細數值
        D['cmd'].setText(f'速度 {cmd:.2f} m/s　轉向 {st.get("cmd_steer", 0):+.3f} rad　'
                         + (colored('Pure Pursuit 正常', OK) if st.get('drive_fresh')
                            else colored('Pure Pursuit 沒有輸出', WARN)))
        D['meas'].setText(('VESC —' if vm is None else f'VESC {vm:+.2f} m/s')
                          + ('' if vt is None else f'　定位估計 {vt:+.2f} m/s'))
        s = st.get('s')
        D['track'].setText('—' if s is None or dd is None else
                           f's = {s:.2f} / {st.get("track_len") or 0:.2f} m　離路線 {dd * 100:+.0f} cm　'
                           f'車頭差 {st.get("heading_err_deg")}°　定位 {age if age is not None else "—"} 秒前')
