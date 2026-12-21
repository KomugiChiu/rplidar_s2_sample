"""Render the three AMCL diagrams in the current directory with Pycairo and Noto Sans CJK TC."""
import cairo as c
import math
ink = '#112e47'
slate = '#476278'
bg = '#f5f8fc'
line = '#bbcfde'
blue = '#2266bb'
teal = '#007967'
amber = '#ad570d'
purple = '#7748aa'
red = '#b34532'
white = '#ffffff'

def canvas(W, H, k=2):
    s = c.ImageSurface(c.FORMAT_ARGB32, int(W * k), int(H * k))
    p = c.Context(s)
    p.scale(k, k)

    def color(h):
        p.set_source_rgb(*[int(h[i:i + 2], 16) / 255 for i in (1, 3, 5)])

    def box(x, y, w, h, r, f, b=None, t=2):
        p.new_path()
        for a, u, v in [(0, x + w - r, y + h - r), (90, x + r, y + h - r), (180, x + r, y + r), (270, x + w - r, y + r)]:
            p.arc(u, v, r, math.radians(a), math.radians(a + 90))
        p.close_path()
        color(f)
        p.fill_preserve()
        if b:
            color(b)
            p.set_line_width(t)
            p.stroke()
        else:
            p.new_path()

    def txt(x, y, z, size=21, col=ink, bold=False, align='c', mono=False):
        p.select_font_face('DejaVu Sans Mono' if mono else 'Noto Sans CJK TC', 0, int(bold))
        p.set_font_size(size)
        color(col)
        a, b, w, h, *_ = p.text_extents(z)
        p.move_to(x - (w / 2 + a if align == 'c' else 0), y - b - h / 2)
        p.show_text(z)
        return w

    def path(pts, col=slate, dash=False, arrow=True):
        p.set_line_width(3.5)
        p.set_line_join(c.LINE_JOIN_ROUND)
        p.set_dash([10, 7] if dash else [])
        color(col)
        p.move_to(*pts[0])
        for pt in pts[1:]:
            p.line_to(*pt)
        p.stroke()
        p.set_dash([])
        if arrow:
            x, y = pts[-1]
            a, b = pts[-2]
            p.save()
            p.translate(x, y)
            p.rotate(math.atan2(y - b, x - a))
            p.move_to(0, 0)
            p.line_to(-15, 7)
            p.line_to(-15, -7)
            p.close_path()
            p.fill()
            p.restore()
    return (s, p, color, box, txt, path)

def draw_flow(out):
    W, H = (1640, 1460)
    s, p, color, box, txt, path = canvas(W, H)

    def label(x, y, z, col=slate, new=False):
        w = len(z) * 12.1 + 23
        box(x - w / 2, y - 17, w, 34, 7, '#e0edff' if new else bg)
        txt(x, y, z, 20, col, True, mono=True)

    def dot(x, y, col):
        color(col)
        p.arc(x, y, 6, 0, 6.284)
        p.fill()

    def node(x, y, w, title, sub, kind=0):
        a, f = [(ink, white), (amber, '#fff4df'), (teal, '#e2f6ef')][kind]
        box(x - w / 2, y - 53, w, 106, 15, f, a if kind else line, 2.5)
        txt(x, y - 17, title, 25, a, True)
        txt(x, y + 22, sub, 20, slate)
    box(0, 0, W, H, 0, bg)
    box(0, 0, W, 150, 0, ink)
    txt(54, 53, 'ROS 2  靜態地圖定位與里程計', 41, white, True, 'l')
    txt(56, 111, 'AMCL   /   C++    •    --odom-fusion   --person-mask', 21, '#b8d9f4', False, 'l', True)
    for x, col, z in [(928, '#60ddbc', '單一節點範圍'), (1160, '#87baff', '新增 Topic'), (1370, '#e4bbff', 'TF 座標轉換')]:
        box(x, 45, 16, 16, 4, col)
        txt(x + 28, 53, z, 21, white, True, 'l')
    txt(1260, 110, '綠色箭頭為節點內傳遞，紫色虛線為 TF', 20, '#d0e2ef')
    node(251, 251, 346, 'RPLIDAR S2', 'rplidar_node')
    node(748, 251, 342, 'RealSense D456', '相機與 IMU')
    node(1365, 251, 410, '人體偵測', 'ai_human_detection_node')
    path([(919, 251), (1160, 251)])
    txt(1040, 222, 'RGB ＋ 對齊深度', 20, slate, True)
    box(139, 398, 946, 410, 25, '#def4ed', teal, 3)
    box(165, 417, 272, 55, 11, teal)
    txt(301, 443, 'scan_deskew', 29, white, True, mono=True)
    txt(466, 444, '單一 ROS 2 節點', 23, teal, True, 'l')

    def fn(x, y, w, title, sub):
        box(x - w / 2, y - 53, w, 106, 13, white, '#93ccbf', 2)
        txt(x, y - 18, title, 25, teal, True)
        txt(x, y + 22, sub, 20, slate)
    fn(356, 556, 370, '掃描旋轉補償', '對齊掃描中點，校正陀螺儀零偏')
    fn(879, 556, 340, '人體回波過濾', '轉到雷射座標，移除人體附近回波')
    fn(621, 707, 486, 'RF2O 位姿協方差調整', '保留位姿，設定 X、Y 和偏航角的變異數下限')
    path([(251, 304), (251, 398)])
    label(251, 348, '/scan')
    path([(748, 304), (748, 373), (495, 373), (495, 398)])
    label(660, 343, '/camera/camera/gyro/sample')
    path([(1365, 304), (1365, 371), (893, 371), (893, 398)])
    label(1250, 340, '/person_infos')
    path([(541, 556), (709, 556)], teal)
    txt(625, 528, '補償掃描', 20, teal, True)
    node(1397, 556, 340, 'RF2O', '雷射里程計')
    path([(1049, 556), (1227, 556)], blue)
    label(1145, 524, '/scan_static', blue, True)
    path([(1155, 556), (1155, 960), (1227, 960)], blue)
    dot(1155, 556, blue)
    path([(1397, 609), (1397, 707), (864, 707)])
    label(1003, 678, '/odom_rf2o')
    box(1145, 696, 20, 22, 0, bg)
    path([(1155, 696), (1155, 718)], blue, False, False)
    node(1397, 809, 340, 'map_server', '載入靜態地圖')
    node(454, 1000, 510, 'ekf_filter_node', '融合位姿差分與轉向角速度  ·  50 Hz')
    node(1397, 1000, 340, 'AMCL', '雷射與靜態地圖匹配')
    path([(1397, 862), (1397, 947)])
    label(1397, 903, '/map')
    path([(621, 760), (621, 947)], blue)
    label(621, 874, '/odom_rf2o_cov', blue, True)
    path([(277, 609), (277, 947)], blue)
    label(277, 874, '/gyro_corrected', blue, True)
    path([(709, 1020), (1227, 1020)], purple, True)
    txt(958, 984, 'TF    odom → base_footprint', 22, purple, True)
    p.save()
    p.translate(0, 62)
    box(165, 1098, 1404, 104, 15, ink)
    txt(867, 1131, 'Nav2 導航與避障', 28, white, True)
    txt(867, 1173, '路徑規劃與控制\u3000\u3000\u3000\u3000全域／局部代價地圖\u3000\u3000\u3000\u3000碰撞監控', 21, '#d1e6f7')
    path([(454, 991), (454, 1098)])
    label(454, 1045, '/odometry/filtered')
    path([(1397, 991), (1397, 1098)], purple, True)
    box(1287, 1026, 220, 38, 0, bg)
    txt(1397, 1045, 'TF    map → odom', 22, purple, True)
    path([(78, 189), (43, 189), (43, 1150), (165, 1150)], red)
    p.save()
    p.translate(43, 803)
    p.rotate(-math.pi / 2)
    box(-160, -21, 320, 42, 4, bg)
    txt(0, 0, '原始 /scan  ·  保留人體回波', 21, red, True)
    p.restore()
    p.restore()
    box(54, 1310, 1532, 98, 12, '#e7eff6')
    txt(82, 1339, '綠框內共用同一個節點，人體過濾直接讀取補償掃描。', 21, teal, True, 'l')
    txt(82, 1379, '人體資料過期或缺少 TF 時，直接轉發該圈掃描。', 19, slate, False, 'l')
    txt(854, 1339, '車身定位    map → odom → base_footprint', 21, ink, True, 'l')
    txt(854, 1379, '超音波 /ultrasonic 用於前方停障，未加入 EKF。', 19, slate, False, 'l')
    s.write_to_png(out)

def draw_module(out, odom):
    W, H = (1440, 1160)
    s, p, color, box, txt, path = canvas(W, H)

    def dot(x, y, r, col):
        color(col)
        p.arc(x, y, r, 0, math.tau)
        p.fill()

    def left(x, y, z, sz=24, col=ink, b=True):
        w = txt(x, y, z, sz, col, b, 'l')
        assert w + x < 1425, (z, w)

    def car(x, y):
        box(x - 35, y - 20, 70, 46, 10, ink)
        for a in [-36, 26]:
            box(x + a, y - 10, 10, 28, 4, slate)
        dot(x, y, 12, white)
        dot(x, y, 7, blue)
        path([(x, y - 12), (x, y - 43)], ink)

    def rays(x, after):
        path([(x - 205, 266), (x + 205, 266)], line, False, False)
        for i in range(-12, 13):
            dx = i * 16
            dy = -181
            a = 0 if after else 0.24 * i / 12
            u = x + dx * math.cos(a) - dy * math.sin(a)
            v = 447 + dy * math.cos(a) + dx * math.sin(a)
            if i % 3 == 0:
                path([(x, 447), (u, v)], '#d7e7f4', False, False)
            dot(u, v, 5, teal if after else amber)
        car(x, 447)

    def people(x, after):
        for j in range(-12, 13):
            if abs(j) < 4:
                continue
            dot(x + 17 * j, 259, 5, blue)
        car(x, 447)
        for a in [-53, 53]:
            path([(x, 407), (x + a, 282)], line, True, False)
        dot(x, 330, 53, '#fef0de')
        p.set_dash([6, 5])
        color(amber)
        p.set_line_width(2)
        p.arc(x, 330, 53, 0, math.tau)
        p.stroke()
        p.set_dash([])
        box(x - 25, 322, 50, 20, 10, slate)
        dot(x, 317, 15, ink)
        for i in range(-3, 4):
            xx = x + i * 10
            yy = 367 - 1.2 * i * i
            if not after:
                dot(xx, yy, 5, red)
        path([(x + 56, 330), (x + 95, 330)], amber, False, False)
        left(x + 106, 330, '半徑 0.30 m', 20, amber)
    box(0, 0, W, H, 0, bg)
    box(0, 0, W, 145, 0, ink)
    left(52, 43, 'ROS 2    /    scan_deskew_node     •     C++', 21, '#93cee9')
    left(52, 98, 'Odom Input   里程計輸入處理' if odom else 'Scan Deskew   雷射掃描旋轉補償', 42, white)
    txt(1310, 77, '02 / 02' if odom else '01 / 02', 28, '#87e3d7', True)
    for i, x in enumerate([354, 1086]):
        box(x - 302, 171, 604, 360, 18, white, line)
        title = (['過濾前   ·   紅點為人體附近的回波', '過濾後   ·   保留可見的牆面回波'] if odom else ['補償前   ·   直牆的回波看起來彎曲', '補償後   ·   對齊同一個車身朝向'])[i]
        txt(x, 209, title, 26, teal if i else amber, True)
        (people if odom else rays)(x, i)
        txt(x, 501, (['追蹤位置投影到雷射平面', '移除回波，不補造被遮住的牆面'] if odom else ['同一圈內，車身持續轉向', '以掃描中點的朝向為基準'])[i], 21, slate)
    path([(670, 350), (767, 350)], blue)
    txt(720, 314, '示意', 20, blue, True)

    def row(n, title, sub, a, b, c, accent):
        y = 555 + n * 147
        box(52, y, 1336, 132, 14, white, line)
        box(52, y, 9, 132, 4, accent)
        left(82, y + 42, title, 27, accent)
        left(82, y + 89, sub, 21, slate)
        path([(427, y + 21), (427, y + 111)], line, False, False)
        for i, z in enumerate([a, b, c]):
            left(458, y + 29 + i * 37, z, 23, ink if i == 0 else slate, i == 0)
    if odom:
        row(0, '①  過濾人體回波', '--person-mask', '/person_infos ＋ 節點內的補償掃描  →  /scan_static  →  RF2O、AMCL', '追蹤中、信心 ≥ 0.5、深度 0.35–5 m、時間差 ≤ 100 ms，以靜態 TF 轉到雷射座標。', '缺 TF、無有效偵測、補償失敗、移除逾 25% 有效點或剩不到 80 點，整圈照送。', teal)
        row(1, '②  設定位姿可信度', '--odom-fusion', '/odom_rf2o  →  檢查座標系與位姿  →  /odom_rf2o_cov  →  EKF', '保留位置和角度，將 X、Y 標準差下限設為 0.02 m，偏航角下限設為 0.05 rad。', '原本較大的變異數維持不變，避免 EKF 過度相信雷射里程計。無效位姿會丟棄。', blue)
        row(2, '③  校正轉向角速度', '--odom-fusion', '相機陀螺儀  →  靜止校正  →  /gyro_corrected  →  EKF', '至少靜止 2 秒估計零偏。校正完成前，EKF 只使用 RF2O。', '保留相機光學座標系，EKF 透過 TF 把光學 Y 軸角速度轉成車身轉向。', purple)
        end = ['EKF 融合位姿差分與角速度，輸出 /odometry/filtered 及 odom → base_footprint。', 'AMCL 負責 map → odom。避障仍使用原始 /scan，人體過濾只用於定位。']
    else:
        row(0, '①  對齊量測時間', 'RPLIDAR S2 ＋ D456', '/scan  ＋  /camera/camera/gyro/sample', '一圈約 100 ms，每一束雷射的量測時間不同。依實際採樣順序配對角速度。', '圈時偏離參考值超過 20% 時修正。若陀螺儀資料還沒到齊，最多等待約 60 ms。', blue)
        row(1, '②  逐束修正角度', '只補償旋轉，不補償平移', '每束校正角度 ＝ 原始角度 ＋ 該束轉角 − 掃描中點轉角', '將相機光學 −Y 角速度扣除零偏後積分。峰值超過 2°/s 才重新分配雷射點。', '補償成功時，時間戳改為掃描中點，並將 time_increment 設為 0。', teal)
        row(2, '③  分開輸出', '定位與建圖規則不同', '/scan_deskew  →  定位用掃描，這一路不做人體過濾', '/scan_mapping  →  供建圖使用，僅在補償成功且峰值 ≤ 120°/s 時發布。', '若陀螺儀未涵蓋整圈，/scan_deskew 轉發未補償掃描，該圈不送建圖。', purple)
        end = ['例子   車身以 90°/s 等速轉向，掃描一圈需 0.1 秒，首尾兩束的朝向就相差約 9°。', '以中點對齊時，第一束約修正 −4.5°，最後一束約修正 +4.5°。上圖為幾何示意。']
    box(52, 1009, 1336, 122, 16, '#dfeef8')
    for i, z in enumerate(end):
        left(82, 1047 + i * 46, z, 24, ink if not i else slate, not i)
    s.write_to_png(out)
if __name__ == '__main__':
    draw_flow('ros2_amcl_cpp_flow.zh-TW.png')
    draw_module('scan_deskew.zh-TW.png', odom=False)
    draw_module('odom_input.zh-TW.png', odom=True)
