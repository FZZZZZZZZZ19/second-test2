/*
 * 视觉识别（与队友 camera_no_comments.c 同一套算法）。
 *
 * 与参考实现的对应关系（保持主题思路完全一致，只改必要的适配细节）：
 *   GetThre / mybinary / mypadding        大津阈值、二值化、边界清零
 *   find_y_start / find_start             底部找白线起点（左右外侧黑点）
 *   white_toward / forward_ready / forward  Moore 邻域爬线（左右边线）
 *   get_first_point / pred_points         车头近点、预瞄点（欧氏距离）
 *   line_seg_dir / line_seg_compact       段方向、压缩成折点
 *   find_cross_at / find_cross_at_vote    矩形边框扫描 + 三尺寸投票
 *   analyze / update_info                 状态(0普通/1三岔/2十字)与补线
 *   fill_none / fill_three_way / fill_four_way
 *   connect_line / make_final_line        补成连续中线 final_line
 *
 * 相对参考实现只做了三类适配（不影响识别结果）：
 *   1) 输入不再是 mt9v03x_image[][], 而是 FrameView + stride；
 *   2) 二值图按位压缩，坐标/方向用最小整型，保证 64 KiB SRAM 放得下；
 *   3) 去掉 SCUT 画图/日志（画图由 integration/debug_view.c 负责），
 *      并把 final_line 的前 TEAM_VISION_LINE_POINTS 个点发布给电控。
 *
 * 电控接口：每帧识别后由 publish_control_line() 把 final_line[0..n-1]
 * （n = min(final_statics, TEAM_VISION_LINE_POINTS)，不够就返回实际个数）
 * 拷贝到 team_vision_line() 返回的结构里，count / fresh / 帧号时间戳齐全。
 */
#include "vision_all.h"

#include <string.h>

#define SCUT_IMAGE_W ((int)APP_WIDTH)
#define SCUT_IMAGE_H ((int)APP_HEIGHT)

/* 单侧巡线点上限：和参考实现一样取 (H+W)*3。 */
enum { MAX_STEP = (SCUT_IMAGE_H + SCUT_IMAGE_W) * 3, LINE_LENGTH = 200 };

_Static_assert(TEAM_VISION_LINE_POINTS <= 255, "count is uint8_t");
_Static_assert(MAX_STEP < 65535, "line indices are int16_t");

/* 8 邻域方向，按屏幕坐标顺时针排列：
 * 0=E 1=SE 2=S 3=SW 4=W 5=NW 6=N 7=NE */
static const int DIR8[8][2] = {
    { 1,  0}, { 1,  1}, { 0,  1}, {-1,  1},
    {-1,  0}, {-1, -1}, { 0, -1}, { 1, -1}
};

static const FrameView *source_frame;

/* 二值图按位存：120*188 字节太占 SRAM，每行 24 字节共 2880 字节。
 * 位序与旧版一致：坐标 (x,y) 在位图 g_binary[y][x>>3] 的 (x&7) 位。 */
static uint8_t g_binary[SCUT_IMAGE_H][(SCUT_IMAGE_W + 7) / 8];

/* 左右边线点列。坐标 x∈[0,187]、y∈[0,119]，uint8_t 足够。
 * 方向 0..7（-1 表示无效）用 int8_t。 */
static uint8_t l_points[MAX_STEP][2], r_points[MAX_STEP][2];
static int8_t l_points_dir[MAX_STEP], r_points_dir[MAX_STEP];
static int l_statics, r_statics;

/* 目标中线（补线结果，最多 LINE_LENGTH 点）与补连续后的 final_line。
 * final_line 容量与参考实现的 MAX_STEP 一致。 */
static int16_t target_mid_line[LINE_LENGTH][2];
static int target_statics;
static int16_t final_line[MAX_STEP][2];
static int final_statics;

/* 起点：白线左右外侧的黑点（find_y_start 给出）。 */
static int lx, ly, rx, ry;
static int first_point_x, first_point_y;

/* 预瞄点（参考实现的 X1/Y1 中点和 X2/Y2 远点）与近段补采点。 */
static int X1 = -1, Y1 = -1, X2 = -1, Y2 = -1;
static int pred_near_x = -1, pred_near_y = -1;

/* 元素状态：0=普通 1=三岔 2=十字（与参考实现一致）。
 * LR/offset_dir/can_retrace 供补线选择使用。 */
static int state = 0;
static int LR = 0;
static int offset_dir = -1;
static int can_retrace = 0;

/* 上一帧的预瞄点缓存：本帧没重新寻到线时沿用（stage=0）。 */
static int px1 = -1, px2 = -1, px3 = -1, py1 = -1, py2 = -1, py3 = -1;

/* 本帧是否重新寻到可用中线：1=新线 0=沿用上一帧。 */
static int is_have_line = 0;

/* 电控接口：本帧 final_line 的前 100 个点。 */
static TeamVisionLine control_line;

/* ---------------- 阈值与二值化 ---------------- */

/**
 * @brief 大津法（Otsu）阈值。
 * @param[in] value 经验偏移量；参考实现传 10。
 * @note 直方图用 uint16_t（最大计数 188*120=22560，不会溢出），
 *       栈占用 512 字节，比 int 版本省一半。
 */
static int GetThre(int value)
{
    uint16_t amount[256];
    int area = SCUT_IMAGE_W * SCUT_IMAGE_H;
    int area_bg = 0;
    int thre = 128;                 /* 全图同灰度时的兜底阈值 */
    float sigma_max = -1.0f;
    unsigned long total_pixel = 0;
    unsigned long sum_bg = 0;
    int x, y;

    memset(amount, 0, sizeof amount);
    for (y = 0; y < SCUT_IMAGE_H; y++) {
        const uint8_t *row = source_frame->pixels + (unsigned)y * source_frame->stride;
        for (x = 0; x < SCUT_IMAGE_W; x++) {
            amount[row[x]]++;
        }
    }

    for (x = 0; x < 256; x++) {
        total_pixel += (unsigned long)amount[x] * x;
    }

    for (x = 0; x < 256; x++) {
        int area_fg;
        float w0, w1, mu0, mu1, sigma;

        sum_bg += (unsigned long)amount[x] * x;
        area_bg += amount[x];
        area_fg = area - area_bg;

        if (area_bg == 0 || area_fg == 0) {
            continue;               /* 空类均值无定义，也避免除零 */
        }

        w0 = (float)area_bg / (float)area;
        w1 = (float)area_fg / (float)area;
        mu0 = (float)sum_bg / (float)area_bg;
        mu1 = (float)(total_pixel - sum_bg) / (float)area_fg;

        sigma = w0 * w1 * (mu0 - mu1) * (mu0 - mu1);   /* Otsu 类间方差 */
        if (sigma > sigma_max) {
            sigma_max = sigma;
            thre = x;
        }
    }
    thre = thre + value;
    if (thre < 0)   { thre = 0; }
    if (thre > 255) { thre = 255; }
    return thre;
}

/**
 * @brief 二值化：灰度 > 阈值记白（位图置 1），否则黑。
 */
static void mybinary(int thre)
{
    memset(g_binary, 0, sizeof g_binary);
    for (int y = 0; y < SCUT_IMAGE_H; y++) {
        const uint8_t *row = source_frame->pixels + (unsigned)y * source_frame->stride;
        for (int x = 0; x < SCUT_IMAGE_W; x++) {
            if (row[x] > thre) {
                g_binary[y][x >> 3] |= (uint8_t)(1u << (x & 7));
            }
        }
    }
}

static void clear_binary_pixel(int x, int y)
{
    g_binary[y][x >> 3] &= (uint8_t)~(1u << (x & 7));
}

/**
 * @brief 把图像四周 pad 圈像素清黑，避免巡边贴边死循环。
 */
static int mypadding(int pad)
{
    if (pad >= 10) {
        return 0;
    } else {
        for (int i = 0; i < pad; i++) {
            int top = i, bottom = SCUT_IMAGE_H - 1 - i;
            int left = i, right = SCUT_IMAGE_W - 1 - i;
            for (int x = 0; x < SCUT_IMAGE_W; x++) {
                clear_binary_pixel(x, top);
                clear_binary_pixel(x, bottom);
            }
            for (int y = 0; y < SCUT_IMAGE_H; y++) {
                clear_binary_pixel(left, y);
                clear_binary_pixel(right, y);
            }
        }
        return 1;
    }
}

static int is_white(int x, int y)
{
    if (x < 0 || x >= SCUT_IMAGE_W || y < 0 || y >= SCUT_IMAGE_H) {
        return 0;
    }
    return (g_binary[y][x >> 3] >> (x & 7)) & 1u;
}

static int myabs(int v)
{
    return (v < 0) ? -v : v;
}

static int mymin(int a, int b)
{
    return a >= b ? b : a;
}

/* ---------------- 起点与爬线 ---------------- */

/**
 * @brief 在某一行里找一段宽度合适的白线，作为起始行。
 * 只接受宽度 3..40 且不贴左右边界的白段，并选中点离画面中心最近的一段。
 */
static int find_y_start(int start_y)
{
    int center = SCUT_IMAGE_W / 2;
    int x = 0;
    int best_left = -1;
    int best_right = -1;
    int best_dist = SCUT_IMAGE_W * 2;

    if (start_y < 0 || start_y >= SCUT_IMAGE_H) {
        return 0;
    }

    while (x < SCUT_IMAGE_W) {
        int left, right, width, mid, dist;

        while (x < SCUT_IMAGE_W && !is_white(x, start_y)) {
            x++;
        }
        if (x >= SCUT_IMAGE_W) {
            break;
        }
        left = x;
        while (x < SCUT_IMAGE_W && is_white(x, start_y)) {
            x++;
        }
        right = x - 1;
        width = right - left + 1;

        if (width < 3 || width > 40) {
            continue;
        }
        if (left <= 0 || right >= SCUT_IMAGE_W - 1) {
            continue;
        }

        mid = (left + right) / 2;
        dist = myabs(mid - center);
        if (dist < best_dist) {
            best_dist = dist;
            best_left = left;
            best_right = right;
        }
    }

    if (best_left < 0) {
        lx = ly = rx = ry = -1;
        return 0;
    }

    lx = best_left - 1;             /* 白线左侧的黑点 */
    ly = start_y;
    rx = best_right + 1;            /* 白线右侧的黑点 */
    ry = start_y;
    return 1;
}

static int find_start(int start_y, int max_line)
{
    int i;
    for (i = 0; i < max_line; i++) {
        int y = start_y - i;
        if (y < 0) {
            break;
        }
        if (find_y_start(y)) {
            return 1;
        }
    }
    lx = ly = rx = ry = -1;
    return 0;
}

static void get_first_point(void)
{
    first_point_x = (lx + rx) / 2;
    first_point_y = (ly + ry) / 2;
}

static void put_info(int x, int y, int dir, int lr)
{
    if (lr == 0) {
        if (l_statics >= MAX_STEP) {
            return;
        }
        l_points[l_statics][0] = (uint8_t)x;
        l_points[l_statics][1] = (uint8_t)y;
        l_points_dir[l_statics] = (int8_t)dir;
        l_statics++;
    } else {
        if (r_statics >= MAX_STEP) {
            return;
        }
        r_points[r_statics][0] = (uint8_t)x;
        r_points[r_statics][1] = (uint8_t)y;
        r_points_dir[r_statics] = (int8_t)dir;
        r_statics++;
    }
}

static void reset_points(void)
{
    l_statics = 0;
    r_statics = 0;
}

/**
 * @brief 沿白线边界走一步（Moore 邻域跟踪）。
 * lr=0 走左边线：从回溯方向开始顺时针找下一个白点；
 * lr=1 走右边线：逆时针找。
 */
static int one_step(int *x, int *y, int *dir, int *bx, int *by, int lr)
{
    int i, di = -1;
    int k, nd, bd, nx, ny;
    int dx = *bx - *x;
    int dy = *by - *y;

    for (i = 0; i < 8; i++) {
        if (DIR8[i][0] == dx && DIR8[i][1] == dy) {
            di = i;
            break;
        }
    }
    if (di < 0) {
        return 0;
    }

    for (k = 1; k <= 8; k++) {
        nd = (lr == 0) ? (di + k) % 8 : (di - k + 8) % 8;
        nx = *x + DIR8[nd][0];
        ny = *y + DIR8[nd][1];

        if (!is_white(nx, ny)) {
            continue;
        }

        /* 新回溯点 = 搜索到白点之前最后一次检查的黑点 */
        bd = (lr == 0) ? (di + k - 1) % 8 : (di - k + 1 + 8) % 8;
        *bx = *x + DIR8[bd][0];
        *by = *y + DIR8[bd][1];
        *x = nx;
        *y = ny;
        *dir = nd;
        return 1;
    }

    return 0;
}

/**
 * @brief 从 (bx,by) 出发，找朝 (tx,ty) 方向最合适的白点。
 * 斜方向乘 707/1000 归一化，避免直方向占便宜。
 */
static int white_toward(int bx, int by, int tx, int ty, int *wx, int *wy)
{
    int k, best = -1, best_score = -1;
    int vx = tx - bx;
    int vy = ty - by;

    for (k = 0; k < 8; k++) {
        int nx = bx + DIR8[k][0];
        int ny = by + DIR8[k][1];
        int dot, score;

        if (!is_white(nx, ny)) {
            continue;
        }
        dot = vx * DIR8[k][0] + vy * DIR8[k][1];
        score = (k & 1) ? (dot * 707) : (dot * 1000);
        if (score > best_score) {
            best_score = score;
            best = k;
        }
    }

    if (best < 0 || best_score <= 0) {
        return 0;
    }
    *wx = bx + DIR8[best][0];
    *wy = by + DIR8[best][1];
    return 1;
}

/**
 * @brief 检查起点两侧是否都能迈出第一步（补线重寻前的可行性判断）。
 */
static int forward_ready(void)
{
    int lxs, lys, rxs, rys;

    if (lx < 0 || ly < 0 || rx < 0 || ry < 0) {
        return 0;
    }
    if (!white_toward(lx, ly, rx, ry, &lxs, &lys)) {
        return 0;
    }
    if (!white_toward(rx, ry, lx, ly, &rxs, &rys)) {
        return 0;
    }
    if (lxs == rxs && lys == rys) {
        return 0;
    }
    return 1;
}

/**
 * @brief 从底部起点同时跟踪白线的左右两条边。
 * 两边各自走到图像边界、回到起点或互相交叉为止。
 * @param[in] ld,rd 左/右第一条边的方向初值（参考实现通常传 6=北）。
 */
static int forward(int ld, int rd)
{
    int lxs, lys, lxb, lyb, ldir;
    int rxs, rys, rxb, ryb, rdir;
    int lstart_x, lstart_y, rstart_x, rstart_y;
    int ldone = 0, rdone = 0;
    int lfail = 0, rfail = 0;
    int met = 0;
    int step = 0;

    reset_points();

    if (!white_toward(lx, ly, rx, ry, &lxs, &lys)) {
        return 0;
    }
    if (!white_toward(rx, ry, lx, ly, &rxs, &rys)) {
        return 0;
    }
    if (lxs == rxs && lys == rys) {
        return 0;
    }

    lxb = lx;  lyb = ly;
    rxb = rx;  ryb = ry;

    lstart_x = lxs; lstart_y = lys;
    rstart_x = rxs; rstart_y = rys;
    ldir = ld;
    rdir = rd;

    put_info(lxs, lys, ldir, 0);
    put_info(rxs, rys, rdir, 1);

    while (step < MAX_STEP - 1 && (!ldone || !rdone)) {
        if (!ldone) {
            if (!one_step(&lxs, &lys, &ldir, &lxb, &lyb, 0)) {
                ldone = 1;
                lfail = 1;
            } else {
                put_info(lxs, lys, ldir, 0);
                if (lys <= 0 || lys >= SCUT_IMAGE_H - 1 ||
                    lxs <= 0 || lxs >= SCUT_IMAGE_W - 1) {
                    ldone = 1;          /* 到达图像边界，正常结束 */
                } else if (lxs == lstart_x && lys == lstart_y) {
                    ldone = 1;          /* 闭合成环 */
                }
            }
        }

        if (!rdone) {
            if (!one_step(&rxs, &rys, &rdir, &rxb, &ryb, 1)) {
                rdone = 1;
                rfail = 1;
            } else {
                put_info(rxs, rys, rdir, 1);
                if (rys <= 0 || rys >= SCUT_IMAGE_H - 1 ||
                    rxs <= 0 || rxs >= SCUT_IMAGE_W - 1) {
                    rdone = 1;
                } else if (rxs == rstart_x && rys == rstart_y) {
                    rdone = 1;
                }
            }
        }

        step++;

        /* 两条边相遇，说明线已经走到头/走丢，停止 */
        if (!ldone && !rdone &&
            myabs(lxs - rxs) <= 1 && myabs(lys - rys) <= 1) {
            met = 1;
            ldone = rdone = 1;
        }
    }

    if (met) {
        return 1;
    }
    if (!ldone || !rdone) {
        return 0;                   /* 步数上限 */
    }
    if (lfail || rfail) {
        return 0;                   /* 有一边中途卡住 */
    }
    return 1;
}

/* ---------------- 预瞄点 ---------------- */

/**
 * @brief 沿 final_line 找预瞄点。
 * @param[in]  distance 预瞄距离（像素，欧氏距离）
 * @param[out] near_mid 近段补采点（1/4 处），可传 0 不要
 * @note 与参考实现一致：从 (W/2, H-3) 起按欧氏距离找第一个够远的点，
 *       X1/Y1 取该点一半处，X2/Y2 取该点。近段补采点沿用旧版 1/4 处，
 *       让电控近距离曲率只受近段影响。
 */
static void pred_points(int distance, TeamPixel *near_mid)
{
    int distance2;
    int mid_x = SCUT_IMAGE_W / 2;
    int mid_y = SCUT_IMAGE_H - 3;
    int dx, dy, dist;
    int is_have = 0, index = -1;

    if (final_statics <= 0) {
        X1 = Y1 = X2 = Y2 = -1;
        if (near_mid != 0) {
            *near_mid = (TeamPixel){-1, -1};
        }
        return;
    }

    if (distance < 0) {
        distance = 0;
    }
    if (distance > 400) {
        distance = 400;
    }
    distance2 = distance * distance;

    for (int i = 0; i < final_statics; i++) {
        dx = final_line[i][0] - mid_x;
        dy = final_line[i][1] - mid_y;
        dist = dx * dx + dy * dy;
        if (dist >= distance2) {
            is_have = 1;
            index = i;
            break;
        }
    }
    if (is_have == 0) {
        index = final_statics - 1;
    }

    /* 近段只取预瞄距离 1/4 处的点，转弯时远端折点不会影响近处前馈 */
    if (near_mid != 0) {
        *near_mid = (TeamPixel){final_line[index / 4][0], final_line[index / 4][1]};
    }
    X1 = final_line[index / 2][0];
    Y1 = final_line[index / 2][1];
    X2 = final_line[index][0];
    Y2 = final_line[index][1];
}

static void get_ppoints(const TeamPixel *near_mid)
{
    px1 = first_point_x;
    px2 = X1;
    px3 = X2;
    py1 = first_point_y;
    py2 = Y1;
    py3 = Y2;
    if (near_mid != 0) {
        pred_near_x = near_mid->x;
        pred_near_y = near_mid->y;
    }
}

static void set_ppoints(TeamPixel *near_mid)
{
    first_point_x = px1;
    X1 = px2;
    X2 = px3;
    first_point_y = py1;
    Y1 = py2;
    Y2 = py3;
    if (near_mid != 0) {
        *near_mid = (TeamPixel){pred_near_x, pred_near_y};
    }
}

static void reset_XY(void)
{
    first_point_x = -1;
    X1 = -1;
    X2 = -1;
    first_point_y = -1;
    Y1 = -1;
    Y2 = -1;
    pred_near_x = -1;
    pred_near_y = -1;
}

static void clear_last_line(void)
{
    px1 = px2 = px3 = py1 = py2 = py3 = -1;
    pred_near_x = pred_near_y = -1;
}

/* 本帧没重新寻到线：沿用上一帧的点；返回 0 表示还没有任何可沿用的结果。 */
static int reuse_last_line(TeamPixel *near_mid)
{
    if (px1 < 0) {
        return 0;
    }
    is_have_line = 0;
    set_ppoints(near_mid);
    return 1;
}

/* ---------------- 段方向 ---------------- */

#define LINE_SEG_STEP 10
/* 最坏情况：MAX_STEP 个点、每 LINE_SEG_STEP 点一段。 */
#define LINE_SEG_MAX ((MAX_STEP + LINE_SEG_STEP - 1) / LINE_SEG_STEP)

static int8_t l_seg_dir[LINE_SEG_MAX];
static int8_t r_seg_dir[LINE_SEG_MAX];
static int l_seg_statics = 0;
static int r_seg_statics = 0;

static int g_seg_step = LINE_SEG_STEP;

/**
 * @brief 把方向向量量化到 8 个方向之一（整数运算，不用 atan2）。
 */
static int dir8_of_vector(int vx, int vy)
{
    int i;
    int best = -1;
    long best_score = 0;

    if (vx == 0 && vy == 0) {
        return -1;
    }

    for (i = 0; i < 8; i++) {
        long dot = (long)vx * DIR8[i][0] + (long)vy * DIR8[i][1];
        long score = (i & 1) ? (dot * 707) : (dot * 1000);
        if (score > best_score) {
            best_score = score;
            best = i;
        }
    }
    return best;
}

/**
 * @brief 按每 seg_step 个点切段，求每一段的合成方向。
 */
static int line_seg_dir(const int8_t *dirs, int n, int seg_step, int8_t *out, int out_max)
{
    int seg = 0;
    int start, end, i;
    int vx, vy, cnt;

    if (dirs == 0 || out == 0 || out_max <= 0 || n <= 0) {
        return 0;
    }
    if (n > MAX_STEP) {
        n = MAX_STEP;
    }
    if (seg_step <= 0) {
        seg_step = LINE_SEG_STEP;
    }

    for (start = 0; start < n && seg < out_max; start += seg_step) {
        end = start + seg_step;
        if (end > n) {
            end = n;
        }

        vx = 0;
        vy = 0;
        cnt = 0;
        for (i = start; i < end; i++) {
            int d = dirs[i];
            if (d < 0 || d > 7) {
                continue;
            }
            vx += DIR8[d][0];
            vy += DIR8[d][1];
            cnt++;
        }

        out[seg] = (cnt > 0) ? (int8_t)dir8_of_vector(vx, vy) : (int8_t)-1;
        seg++;
    }

    return seg;
}

static int get_line_seg_dir(int seg_step)
{
    if (seg_step <= 0) {
        seg_step = LINE_SEG_STEP;
    }
    g_seg_step = seg_step;

    l_seg_statics = line_seg_dir(l_points_dir, l_statics, seg_step,
                                 l_seg_dir, LINE_SEG_MAX);
    r_seg_statics = line_seg_dir(r_points_dir, r_statics, seg_step,
                                 r_seg_dir, LINE_SEG_MAX);

    return mymin(l_seg_statics, r_seg_statics);
}

/* ---------------- 段方向压缩与折点 ---------------- */

#define LINE_COMPACT_N 10

static int8_t l_seg_dir_pack[LINE_SEG_MAX];
static int8_t r_seg_dir_pack[LINE_SEG_MAX];
static int l_seg_pack_statics = 0;
static int r_seg_pack_statics = 0;

static int8_t l_seg_pack_start[LINE_SEG_MAX];
static int8_t r_seg_pack_start[LINE_SEG_MAX];

static int l_first_bend_x = -1;
static int l_first_bend_y = -1;
static int r_first_bend_x = -1;
static int r_first_bend_y = -1;

static void reset_first_bends(void)
{
    l_first_bend_x = -1;
    l_first_bend_y = -1;
    r_first_bend_x = -1;
    r_first_bend_y = -1;
}

/**
 * @brief 按 run 压缩段方向数组：只处理最下面的 LINE_COMPACT_N 段，
 *        删掉长度不足 min_run 的 run，连续相同方向合并成一个。
 */
static int line_seg_compact(const int8_t *src, int n, int8_t *dst, int dst_max,
                            int min_run, int8_t *starts)
{
    int i, k, run_len, out;

    if (dst == 0 || dst_max <= 0) {
        return 0;
    }

    for (k = 0; k < dst_max; k++) {
        dst[k] = -1;
        if (starts != 0) {
            starts[k] = -1;
        }
    }
    if (src == 0 || n <= 0) {
        return 0;
    }
    if (n > LINE_SEG_MAX) {
        n = LINE_SEG_MAX;
    }
    if (n > LINE_COMPACT_N) {
        n = LINE_COMPACT_N;
    }
    if (min_run < 1) {
        min_run = 2;
    }

    out = 0;
    i = 0;
    while (i < n && out < dst_max) {
        run_len = 0;
        while (i + run_len < n && src[i + run_len] == src[i]) {
            run_len++;
        }

        if (src[i] >= 0 && src[i] <= 7 && run_len >= min_run &&
            (out == 0 || dst[out - 1] != src[i])) {
            dst[out] = src[i];
            if (starts != 0) {
                starts[out] = (int8_t)i;
            }
            out++;
        }
        i += run_len;
    }

    return out;
}

/**
 * @brief 求压缩结果里"第一个折点"的坐标。
 *        折点就是第一段方向变成第二段方向的那个点。
 */
static int first_bend_xy(const uint8_t (*pts)[2], int pt_cnt, const int8_t *starts, int cnt,
                         int *out_x, int *out_y)
{
    int seg, pt;

    if (out_x != 0) { *out_x = -1; }
    if (out_y != 0) { *out_y = -1; }

    if (pts == 0 || starts == 0 || cnt < 2) {
        return 0;
    }

    seg = starts[1];
    pt = seg * g_seg_step;
    if (seg < 0 || pt < 0 || pt >= pt_cnt) {
        return 0;
    }

    if (out_x != 0) { *out_x = pts[pt][0]; }
    if (out_y != 0) { *out_y = pts[pt][1]; }
    return 1;
}

static int get_line_seg_dir_compact(int min_run)
{
    l_seg_pack_statics = line_seg_compact(l_seg_dir, l_seg_statics,
                                          l_seg_dir_pack, LINE_SEG_MAX,
                                          min_run, l_seg_pack_start);
    r_seg_pack_statics = line_seg_compact(r_seg_dir, r_seg_statics,
                                          r_seg_dir_pack, LINE_SEG_MAX,
                                          min_run, r_seg_pack_start);

    first_bend_xy(l_points, l_statics, l_seg_pack_start, l_seg_pack_statics,
                  &l_first_bend_x, &l_first_bend_y);
    first_bend_xy(r_points, r_statics, r_seg_pack_start, r_seg_pack_statics,
                  &r_first_bend_x, &r_first_bend_y);

    return mymin(l_seg_pack_statics, r_seg_pack_statics);
}

/* ---------------- 补连续中线 ---------------- */

static void reset_target_line(void)
{
    for (int i = 0; i < LINE_LENGTH; i++) {
        target_mid_line[i][0] = -1;
        target_mid_line[i][1] = -1;
    }
    target_statics = 0;
}

/**
 * @brief 把一段可能间断的折线补成 8 邻接的连续折线。
 * @note 先把起始点 (fx,fy) 放进 dst；之后每读一个点，如果和上一个写入的
 *       点不相邻，就按直线补中间点；重复点跳过，坐标 < 0 的无效点跳过。
 */
static int connect_line(const int16_t (*src)[2], int n, int fx, int fy,
                        int16_t (*dst)[2], int dst_max)
{
    int i, out = 0;
    int px = 0, py = 0;
    int have = 0;

    if (dst == 0 || dst_max <= 0) {
        return 0;
    }
    if (src == 0) {
        n = 0;
    }
    if (n > LINE_LENGTH) {
        n = LINE_LENGTH;
    }

    if (fx >= 0 && fy >= 0) {
        dst[0][0] = (int16_t)fx;
        dst[0][1] = (int16_t)fy;
        px = fx;
        py = fy;
        have = 1;
        out = 1;
    }

    for (i = 0; i < n && out < dst_max; i++) {
        int x = src[i][0];
        int y = src[i][1];
        int dx, dy, adx, ady, steps, t;

        if (x < 0 || y < 0) {
            continue;
        }
        if (have && x == px && y == py) {
            continue;
        }

        if (have) {
            dx = x - px;
            dy = y - py;
            adx = (dx < 0) ? -dx : dx;
            ady = (dy < 0) ? -dy : dy;
            steps = (adx > ady) ? adx : ady;

            for (t = 1; t < steps && out < dst_max; t++) {
                dst[out][0] = (int16_t)(px + (dx * t) / steps);
                dst[out][1] = (int16_t)(py + (dy * t) / steps);
                out++;
            }
        }

        if (out < dst_max) {
            dst[out][0] = (int16_t)x;
            dst[out][1] = (int16_t)y;
            out++;
            px = x;
            py = y;
            have = 1;
        }
    }

    return out;
}

static int make_final_line(int fx, int fy)
{
    final_statics = connect_line(target_mid_line, target_statics,
                                 fx, fy, final_line, MAX_STEP);
    return final_statics;
}

/* ---------------- 十字/三岔识别（边框扫描 + 投票） ---------------- */

#define CROSS_MAX 8

static int16_t cross_x[CROSS_MAX];
static int16_t cross_y[CROSS_MAX];
static int cross_cnt = 0;
static int group_cnt = 0;

static int16_t cross_rect_x0 = -1;
static int16_t cross_rect_y0 = -1;
static int16_t cross_rect_x1 = -1;
static int16_t cross_rect_y1 = -1;

static int rect_width = 60;
static int rect_height = 60;

#define RECT_EDGE_MARGIN 2

static void cross_group(int sx, int sy, int ex, int ey)
{
    if (cross_cnt + 2 > CROSS_MAX) {
        return;
    }
    cross_x[cross_cnt] = (int16_t)sx; cross_y[cross_cnt] = (int16_t)sy; cross_cnt++;
    cross_x[cross_cnt] = (int16_t)ex; cross_y[cross_cnt] = (int16_t)ey; cross_cnt++;
    group_cnt++;
}

/**
 * @brief 沿矩形边框走一圈的第 k 个点（下边→左边→上边→右边，角点只算一次）。
 * @return 整个边框的点数
 */
static int cross_path_point(int x0, int y0, int x1, int y1, int k,
                            int *px, int *py)
{
    int x_mid = (x0 + x1) / 2;
    int la = x_mid - x0 + 1;
    int lb = y1 - y0;
    int lc = x1 - x0;
    int ld = y1 - y0;
    int le = x1 - 1 - x_mid;

    if (k < la) {
        *px = x_mid - k;
        *py = y1;
    } else if ((k -= la) < lb) {
        *px = x0;
        *py = y1 - 1 - k;
    } else if ((k -= lb) < lc) {
        *px = x0 + 1 + k;
        *py = y0;
    } else if ((k -= lc) < ld) {
        *px = x1;
        *py = y0 + 1 + k;
    } else {
        k -= ld;
        *px = x1 - 1 - k;
        *py = y1;
    }

    return la + lb + lc + ld + le;
}

static void rect_edges_at_size(int cx, int cy, int width, int height,
                               int *x0, int *y0, int *x1, int *y1)
{
    int half_w, half_h;
    int ex0, ey0, ex1, ey1;

    half_w = (width  > 0) ? width  / 2 : 0;
    half_h = (height > 0) ? height / 2 : 0;

    ex0 = cx - half_w;
    ey0 = cy - half_h;
    ex1 = cx + half_w;
    ey1 = cy + half_h;

    if (ex0 < RECT_EDGE_MARGIN) { ex0 = RECT_EDGE_MARGIN; }
    if (ey0 < RECT_EDGE_MARGIN) { ey0 = RECT_EDGE_MARGIN; }
    if (ex1 > SCUT_IMAGE_W - 1 - RECT_EDGE_MARGIN) {
        ex1 = SCUT_IMAGE_W - 1 - RECT_EDGE_MARGIN;
    }
    if (ey1 > SCUT_IMAGE_H - 1 - RECT_EDGE_MARGIN) {
        ey1 = SCUT_IMAGE_H - 1 - RECT_EDGE_MARGIN;
    }

    if (ex0 > ex1) { int t = ex0; ex0 = ex1; ex1 = t; }
    if (ey0 > ey1) { int t = ey0; ey0 = ey1; ey1 = t; }

    if (x0) { *x0 = ex0; }
    if (y0) { *y0 = ey0; }
    if (x1) { *x1 = ex1; }
    if (y1) { *y1 = ey1; }
}

static void rect_edges_at(int cx, int cy, int *x0, int *y0, int *x1, int *y1)
{
    rect_edges_at_size(cx, cy, rect_width, rect_height,
                       x0, y0, x1, y1);
}

/**
 * @brief 在 (cx,cy) 处按当前矩形边框扫描白段，得到若干"组"（每段两端的黑白跳变）。
 * @return 组数
 */
static int find_cross_at(int cx, int cy)
{
    int x0, y0, x1, y1;
    int n, k;
    int x = 0, y = 0;
    int px = 0, py = 0;
    int prev_w = 0;
    int trans = 0;
    int run_open = 0;
    int run_bx = -1, run_by = -1;
    int run_head = 0;
    int fx = -1, fy = -1;
    int head_after_x = -1, head_after_y = -1;
    int head_done = 0;

    cross_cnt = 0;
    group_cnt = 0;
    for (k = 0; k < CROSS_MAX; k++) {
        cross_x[k] = -1;
        cross_y[k] = -1;
    }

    rect_edges_at(cx, cy, &x0, &y0, &x1, &y1);
    cross_rect_x0 = (int16_t)x0; cross_rect_y0 = (int16_t)y0;
    cross_rect_x1 = (int16_t)x1; cross_rect_y1 = (int16_t)y1;
    if (x1 - x0 < 1 || y1 - y0 < 1) {
        return 0;
    }

    n = cross_path_point(x0, y0, x1, y1, 0, &x, &y);

    for (k = 0; k < n; k++) {
        int w;

        cross_path_point(x0, y0, x1, y1, k, &x, &y);
        w = is_white(x, y);

        if (k == 0) {
            fx = x; fy = y;
        } else if (w != prev_w) {
            trans++;
        }

        if (w) {
            if (!run_open) {
                run_open = 1;
                run_head = (k == 0);
                run_bx = px;
                run_by = py;
            }
        } else if (run_open) {
            run_open = 0;
            if (run_head) {
                head_after_x = x;
                head_after_y = y;
                head_done = 1;
            } else {
                cross_group(run_bx, run_by, x, y);
            }
        }

        px = x;
        py = y;
        prev_w = w;
    }

    if (trans == 0) {
        return 0;
    }

    if (run_open) {
        if (head_done) {
            cross_group(run_bx, run_by, head_after_x, head_after_y);
        } else {
            cross_group(run_bx, run_by, fx, fy);
        }
    } else if (head_done) {
        cross_group(px, py, head_after_x, head_after_y);
    }

    return group_cnt;
}

#define CROSS_VOTE_N         3
#define CROSS_VOTE_SIZE_STEP 2

/**
 * @brief 用 3 个尺寸的矩形各扫一次，组数投票一致才认可。
 * @param[out] voted_groups 投票得到的组数
 */
static int find_cross_at_vote(int cx, int cy, int *voted_groups)
{
    int box_groups[CROSS_VOTE_N];
    int box_cross_cnt[CROSS_VOTE_N];
    int box_x0[CROSS_VOTE_N], box_y0[CROSS_VOTE_N];
    int box_x1[CROSS_VOTE_N], box_y1[CROSS_VOTE_N];
    int16_t snap_x[CROSS_VOTE_N][CROSS_MAX];
    int16_t snap_y[CROSS_VOTE_N][CROSS_MAX];
    int base_width = rect_width;
    int base_height = rect_height;
    int voted = -1;
    int chosen = -1;
    int i, k;

    if (voted_groups == 0) {
        return 0;
    }
    *voted_groups = -1;

    for (i = 0; i < CROSS_VOTE_N; i++) {
        rect_width = base_width + i * CROSS_VOTE_SIZE_STEP;
        rect_height = base_height + i * CROSS_VOTE_SIZE_STEP;
        box_groups[i] = find_cross_at(cx, cy);
        box_cross_cnt[i] = cross_cnt;
        box_x0[i] = cross_rect_x0;
        box_y0[i] = cross_rect_y0;
        box_x1[i] = cross_rect_x1;
        box_y1[i] = cross_rect_y1;
        for (k = 0; k < CROSS_MAX; k++) {
            snap_x[i][k] = cross_x[k];
            snap_y[i][k] = cross_y[k];
        }
    }

    rect_width = base_width;
    rect_height = base_height;

    if (box_groups[0] == box_groups[1] ||
        box_groups[0] == box_groups[2]) {
        voted = box_groups[0];
    } else if (box_groups[1] == box_groups[2]) {
        voted = box_groups[1];
    }

    if (voted < 0) {
        cross_cnt = 0;
        group_cnt = 0;
        cross_rect_x0 = -1;
        cross_rect_y0 = -1;
        cross_rect_x1 = -1;
        cross_rect_y1 = -1;
        for (k = 0; k < CROSS_MAX; k++) {
            cross_x[k] = -1;
            cross_y[k] = -1;
        }
        return 0;
    }

    for (i = 0; i < CROSS_VOTE_N; i++) {
        if (box_groups[i] == voted) {
            chosen = i;
            break;
        }
    }
    if (chosen < 0) {
        return 0;
    }

    group_cnt = voted;
    cross_cnt = box_cross_cnt[chosen];
    cross_rect_x0 = (int16_t)box_x0[chosen];
    cross_rect_y0 = (int16_t)box_y0[chosen];
    cross_rect_x1 = (int16_t)box_x1[chosen];
    cross_rect_y1 = (int16_t)box_y1[chosen];
    for (k = 0; k < CROSS_MAX; k++) {
        cross_x[k] = snap_x[chosen][k];
        cross_y[k] = snap_y[chosen][k];
    }

    *voted_groups = voted;
    return 1;
}

/**
 * @brief 点在矩形边框上的序号（从下边左端开始顺时针）。
 */
static int border_order_index(int px, int py)
{
    int x0 = cross_rect_x0, y0 = cross_rect_y0;
    int x1 = cross_rect_x1, y1 = cross_rect_y1;
    int la, lb, lc;

    if (x1 <= x0 || y1 <= y0) {
        return -1;
    }
    la = x1 - x0 + 1;
    lb = y1 - y0;
    lc = x1 - x0;

    if (py == y1 && px >= x0) {
        return px - x0;
    }
    if (px == x1 && py < y1) {
        return la + (y1 - 1 - py);
    }
    if (py == y0 && px < x1) {
        return la + lb + (x1 - 1 - px);
    }
    if (px == x0) {
        return la + lb + lc + (py - y0 - 1);
    }
    return -1;
}

#define CROSS_DIR_CCW   0
#define CROSS_DIR_CW    1

/**
 * @brief 取相隔一组（本组的前/后第二组）的组号，用来换到对向出口。
 *        边框上一组白段 = 两条边，所以同一方向的下一个出口隔 2 组。
 */
static int cross_next2_group(int g, int dir)
{
    int idx[CROSS_MAX / 2];
    int ord[CROSS_MAX / 2];
    int n, i, j, t, pos;

    if (g < 0 || g >= group_cnt || group_cnt < 3) {
        return -1;
    }
    if (dir != CROSS_DIR_CCW && dir != CROSS_DIR_CW) {
        return -1;
    }
    if (cross_rect_x1 <= cross_rect_x0 || cross_rect_y1 <= cross_rect_y0) {
        return -1;
    }

    n = group_cnt;
    if (n > CROSS_MAX / 2) {
        n = CROSS_MAX / 2;
    }

    for (i = 0; i < n; i++) {
        int a = border_order_index(cross_x[2 * i], cross_y[2 * i]);
        int b = border_order_index(cross_x[2 * i + 1], cross_y[2 * i + 1]);
        idx[i] = (a < b) ? a : b;
        ord[i] = i;
    }

    for (i = 0; i + 1 < n; i++) {
        for (j = i + 1; j < n; j++) {
            if (idx[ord[j]] < idx[ord[i]]) {
                t = ord[i];
                ord[i] = ord[j];
                ord[j] = t;
            }
        }
    }

    pos = 0;
    for (i = 0; i < n; i++) {
        if (ord[i] == g) {
            pos = i;
        }
    }

    if (dir == CROSS_DIR_CW) {
        return ord[(pos - 2 + n) % n];
    }
    return ord[(pos + 2) % n];
}

/**
 * @brief 扫描矩形的中心：优先取左右第一个折点的中点，并上移 15 像素。
 */
static void get_center(int *cx, int *cy)
{
    int l_ok = (l_first_bend_x >= 0 && l_first_bend_y >= 0);
    int r_ok = (r_first_bend_x >= 0 && r_first_bend_y >= 0);

    if (l_ok && r_ok) {
        *cx = (l_first_bend_x + r_first_bend_x) / 2;
        *cy = (l_first_bend_y + r_first_bend_y - 10 - 5) / 2;
    } else if (l_ok) {
        *cx = l_first_bend_x;
        *cy = l_first_bend_y - 10 - 5;
    } else if (r_ok) {
        *cx = r_first_bend_x;
        *cy = r_first_bend_y - 10 - 5;
    } else {
        *cx = SCUT_IMAGE_W / 2;
        *cy = SCUT_IMAGE_H - 11;
    }
}

#define GROUP_SIDE_MID_X 8

/**
 * @brief 判断某个白段组在横向上的位置：0=中间 1=左 2=右。
 */
static int group_side_type(int g)
{
    int i;
    int ref_x;
    int left = 0, mid = 0, right = 0;

    if (g < 0 || g >= group_cnt) {
        return -1;
    }

    ref_x = (cross_x[2 * g] + cross_x[2 * g + 1]) / 2;

    for (i = 0; i < group_cnt; i++) {
        int mx;

        if (i == g) {
            continue;
        }
        mx = (cross_x[2 * i] + cross_x[2 * i + 1]) / 2;
        if (mx < ref_x - GROUP_SIDE_MID_X) {
            left++;
        } else if (mx > ref_x + GROUP_SIDE_MID_X) {
            right++;
        } else {
            mid++;
        }
    }

    if (left == 1 && right == 1 && mid == 1) {
        return 0;
    }
    if (left >= 2) {
        return 1;
    }
    if (right >= 2) {
        return 2;
    }
    return -1;
}

/* ---------------- 元素判断与补线 ---------------- */

/**
 * @brief 根据矩形扫描的组数更新元素状态（与参考实现一致）。
 *        4 组及以上=十字；3 组=三岔，并按左右组数决定走哪一侧。
 */
static void analyze(void)
{
    int cx = 0, cy = 0;
    int i, left_cnt = 0;
    int voted_groups = 0;

    get_center(&cx, &cy);
    if (!find_cross_at_vote(cx, cy, &voted_groups)) {
        state = 0;
        return;
    }
    group_cnt = voted_groups;

    if (group_cnt >= 4) {
        state = 2;
        return;
    }

    if (group_cnt == 3) {
        for (i = 0; i < group_cnt; i++) {
            if (cross_x[2 * i] < cx) {
                left_cnt++;
            }
        }
        LR = (left_cnt * 2 >= group_cnt) ? 1 : 0;
        state = 1;
        return;
    }

    state = 0;
}

/**
 * @brief 普通路段：左右边线按点号取中点。
 */
static void fill_none(void)
{
    int i, n;

    reset_target_line();

    n = mymin(l_statics, r_statics);
    n = mymin(n, LINE_LENGTH);
    for (i = 0; i < n; i++) {
        target_mid_line[i][0] = (int16_t)((l_points[i][0] + r_points[i][0]) / 2);
        target_mid_line[i][1] = (int16_t)((l_points[i][1] + r_points[i][1]) / 2);
    }
    target_statics = n;
}

/**
 * @brief 三岔/环岛入口：沿单侧边线平移 offsetx 像素作为目标中线。
 */
static void fill_three_way(int lr, int offsetx)
{
    int i, n;

    reset_target_line();

    if (lr == 0) {
        n = mymin(l_statics, LINE_LENGTH);
        for (i = 0; i < n; i++) {
            target_mid_line[i][0] = (int16_t)(l_points[i][0] + offsetx);
            target_mid_line[i][1] = (int16_t)l_points[i][1];
        }
        target_statics = n;
    } else {
        n = mymin(r_statics, LINE_LENGTH);
        for (i = 0; i < n; i++) {
            target_mid_line[i][0] = (int16_t)(r_points[i][0] - offsetx);
            target_mid_line[i][1] = (int16_t)r_points[i][1];
        }
        target_statics = n;
    }
}

static int is_near(int x1, int x2, int y1, int y2)
{
    if (myabs(x1 - x2) <= 1 && myabs(y1 - y2) <= 1) {
        return 1;
    }
    return 0;
}

static int is_near2(int x1, int x2, int y1, int y2)
{
    if (myabs(x1 - x2) <= 2 && myabs(y1 - y2) <= 2) {
        return 1;
    }
    return 0;
}

static int if_have_near(int x1, int y1, int x2, int y2)
{
    int i;

    for (i = 0; i < group_cnt; i++) {
        if (is_near2(x1, cross_x[2 * i], y1, cross_y[2 * i]) &&
            is_near2(x2, cross_x[2 * i + 1], y2, cross_y[2 * i + 1])) {
            return i;
        }
        if (is_near2(x1, cross_x[2 * i + 1], y1, cross_y[2 * i + 1]) &&
            is_near2(x2, cross_x[2 * i], y2, cross_y[2 * i])) {
            return i;
        }
    }

    for (i = 0; i < group_cnt; i++) {
        if (is_near(x1, cross_x[2 * i], y1, cross_y[2 * i]) ||
            is_near(x1, cross_x[2 * i + 1], y1, cross_y[2 * i + 1]) ||
            is_near(x2, cross_x[2 * i], y2, cross_y[2 * i]) ||
            is_near(x2, cross_x[2 * i + 1], y2, cross_y[2 * i + 1])) {
            return i;
        }
    }
    return -1;
}

/**
 * @brief 十字/四岔：先沿中线走到第一个白段组，再换到对向出口补线。
 *        换出口后如果起点能重新爬线，就回头补一段真实线，否则继续沿原中线。
 */
static void fill_four_way(void)
{
    int j;
    int group_index = -1;
    int next_group_index;

    reset_target_line();

    for (j = 0; j < mymin(l_statics, r_statics) && target_statics < LINE_LENGTH; j++) {
        group_index = if_have_near(l_points[j][0], l_points[j][1],
                                   r_points[j][0], r_points[j][1]);
        if (group_index != -1) {
            break;
        }
        target_mid_line[target_statics][0] =
            (int16_t)((l_points[j][0] + r_points[j][0]) / 2);
        target_mid_line[target_statics][1] =
            (int16_t)((l_points[j][1] + r_points[j][1]) / 2);
        target_statics++;
    }

    if (group_index >= 0) {
        offset_dir = group_side_type(group_index);
        next_group_index = cross_next2_group(group_index, CROSS_DIR_CCW);
        if (next_group_index >= 0 && next_group_index < group_cnt) {
            lx = cross_x[2 * next_group_index];
            ly = cross_y[2 * next_group_index];
            rx = cross_x[2 * next_group_index + 1];
            ry = cross_y[2 * next_group_index + 1];
            if (lx > rx) {
                int t;
                t = lx; lx = rx; rx = t;
                t = ly; ly = ry; ry = t;
            }

            if (forward_ready()) {
                can_retrace = 1;    /* 可以再次爬线 */
            }
        }
    }

    if (can_retrace) {
        int ld, rd = -1;
        if (offset_dir == 0) {
            ld = 6; rd = 6;
        } else if (offset_dir == 1) {
            ld = 5; rd = 5;
        } else if (offset_dir == 2) {
            ld = 7; rd = 7;
        } else {
            ld = rd = 6;
        }
        forward(ld, rd);

        for (j = 0; j < mymin(l_statics, r_statics) && target_statics < LINE_LENGTH; j++) {
            target_mid_line[target_statics][0] =
                (int16_t)((l_points[j][0] + r_points[j][0]) / 2);
            target_mid_line[target_statics][1] =
                (int16_t)((l_points[j][1] + r_points[j][1]) / 2);
            target_statics++;
        }
        return;
    }

    for (; j < mymin(l_statics, r_statics) && target_statics < LINE_LENGTH; j++) {
        target_mid_line[target_statics][0] =
            (int16_t)((l_points[j][0] + r_points[j][0]) / 2);
        target_mid_line[target_statics][1] =
            (int16_t)((l_points[j][1] + r_points[j][1]) / 2);
        target_statics++;
    }
}

static void update_info(void)
{
    can_retrace = 0;
    offset_dir = -1;
    if (state == 0) {
        fill_none();
    } else if (state == 1) {
        fill_three_way(LR, 6);
    } else if (state == 2) {
        fill_four_way();
    }
}

/* ---------------- 电控接口与对外入口 ---------------- */

/**
 * @brief 兼容 V1.8 的元素编码：参考实现的 0=普通、1=三岔、2=十字，
 *        接入层沿用旧编码 0=普通、1=十字、2=Y/三岔。
 */
static int element_code(int s)
{
    if (s == 2) {
        return 1;               /* 十字 -> 旧的 1 */
    }
    if (s == 1) {
        return 2;               /* 三岔 -> 旧的 2 */
    }
    return 0;
}

/**
 * @brief 把 final_line 的前 TEAM_VISION_LINE_POINTS 个点发布给电控。
 * @note  n = min(final_statics, TEAM_VISION_LINE_POINTS)：点数不足就原样返回，
 *        不会补无效点。fresh=1 表示本帧重新寻到线；fresh=0 表示沿用上一帧。
 */
static void publish_control_line(void)
{
    int n = final_statics;

    if (n < 0) {
        n = 0;
    }
    if (n > TEAM_VISION_LINE_POINTS) {
        n = TEAM_VISION_LINE_POINTS;
    }

    control_line.frame_id = source_frame ? source_frame->frame_id : 0;
    control_line.capture_ms = source_frame ? source_frame->capture_ms : 0;
    control_line.count = (uint8_t)n;
    control_line.fresh = (is_have_line != 0);
    control_line.element = (uint8_t)element_code(state);
    for (int i = 0; i < n; i++) {
        control_line.point[i].x = (uint8_t)final_line[i][0];
        control_line.point[i].y = (uint8_t)final_line[i][1];
    }
}

/**
 * @brief 本次 final_line 的前 100 个点（电控读取入口）。
 * @return 只读结构指针；count=0 表示没有可用点。
 */
const TeamVisionLine *team_vision_line(void)
{
    return &control_line;
}

void team_vision_reset(void)
{
    state = 0;
    LR = 0;
    offset_dir = -1;
    can_retrace = 0;
    is_have_line = 0;

    reset_points();
    reset_target_line();
    reset_first_bends();
    reset_XY();
    clear_last_line();

    final_statics = 0;
    memset(&control_line, 0, sizeof control_line);
}

/**
 * @brief 一帧识别：与 camera_no_comments.c 的 camera_process 相同流程。
 * @param[in]  frame      稳定帧
 * @param[in]  preview_px 预瞄距离（对应参考实现 pred_points(65) 的 65）
 * @param[out] points     近点、中点、远点（屏幕坐标）
 * @param[out] near_mid   近段补采点，可传 0
 * @param[out] element    元素编码（0 普通 / 1 十字 / 2 三岔）
 * @param[out] stage      1=本帧新线 0=沿用上一帧
 * @return 是否有可供上层使用的点
 */
bool team_vision_points(const FrameView *frame, int preview_px, TeamPixel points[3],
                        TeamPixel *near_mid, int *element, int *stage)
{
    if (element) {
        *element = -1;
    }
    if (stage) {
        *stage = -1;
    }
    if (near_mid) {
        *near_mid = (TeamPixel){-1, -1};
    }
    if (points) {
        points[0] = points[1] = points[2] = (TeamPixel){-1, -1};
    }

    if (!frame || !frame->pixels || frame->width != APP_WIDTH ||
        frame->height != APP_HEIGHT || frame->stride < frame->width) {
        return false;
    }

    source_frame = frame;
    reset_points();
    reset_XY();
    lx = ly = rx = ry = -1;

    int thre = GetThre(10);
    mybinary(thre);
    mypadding(2);
    if (find_start(SCUT_IMAGE_H - 3, 10)) {
        forward(6, 6);
        get_first_point();

        get_line_seg_dir(0);
        get_line_seg_dir_compact(2);

        analyze();
        update_info();
        make_final_line(first_point_x, first_point_y);
        if (final_statics <= 5) {
            /* 没形成可用中线：本帧不算"重新寻到线"，沿用上一帧的点 */
            is_have_line = 0;
            set_ppoints(near_mid);
        } else {
            is_have_line = 1;
            pred_points(preview_px, near_mid);
            get_ppoints(near_mid);
        }
    } else {
        /* 找不到起点：清掉本帧巡线结果，元素状态回到普通，沿用上一帧的点 */
        reset_points();
        reset_first_bends();
        state = 0;
        is_have_line = 0;
        set_ppoints(near_mid);
    }

    publish_control_line();

    if (is_have_line == 0 && !reuse_last_line(near_mid)) {
        /* 还没有任何成功寻线的结果，没有状态可以保持 */
        if (element) {
            *element = -1;
        }
        if (stage) {
            *stage = -1;
        }
        return false;
    }

    if (element) {
        *element = element_code(state);
    }
    if (stage) {
        *stage = is_have_line;
    }
    if (points) {
        points[0] = (TeamPixel){first_point_x, first_point_y};
        points[1] = (TeamPixel){X1, Y1};
        points[2] = (TeamPixel){X2, Y2};
    }
    return true;
}

/* Read-only view of the centreline traced in the latest frame: x,y pairs in native pixels, near to far.
 * Returns NULL when the last frame reused a cached line: the centreline then belongs to an older frame. */
const int16_t *team_vision_path(int *count)
{
    if (!count || !is_have_line || final_statics <= 5) {
        if (count)
            *count = 0;
        return 0;
    }
    *count = final_statics;
    return &final_line[0][0];
}
