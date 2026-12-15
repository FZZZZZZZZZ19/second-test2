/*
 * 视觉识别（与队友的参考实现 camera.c 同一套算法）。
 *
 * 主流程：大津阈值 → 底部找白线起点 → Moore 邻域爬出左右边线 →
 * 段方向角 + 滤波 + 按角度合并折点 → turn_type()/analyze_dir() 判元素
 * （直角/十字/Y/环岛进出）→ 按元素补中线 → connect_line 补成连续 final_line。
 *
 * 与参考实现的差异只在工程适配上（不影响识别结果）：
 *   1) 输入是 FrameView（pixels + stride），不再直接读 mt9v03x_image；
 *   2) 二值图按位压缩，点坐标 uint8_t、段方向角 int16_t、方向码 int8_t、
 *      中线 int16_t，目标线数组改用最小容量，保证 64 KiB SRAM 放得下；
 *   3) 去掉 SCUT 画图/日志（画面标记由 integration/debug_view.c 绘制）；
 *   4) 补线/压缩都按 LINE_LENGTH / FINAL_LINE_MAX 截断（参考实现这一版
 *      也已经在补线里做了同样的截断）；
 *   5) 每帧把 final_line 的前 TEAM_VISION_LINE_POINTS 个点发布给电控。
 */
#include "vision_all.h"

#include <math.h>
#include <string.h>

#define SCUT_IMAGE_H ((int)APP_HEIGHT)
#define SCUT_IMAGE_W ((int)APP_WIDTH)
enum { MAX_STEP = (SCUT_IMAGE_H + SCUT_IMAGE_W), LINE_LENGTH = 200 };
static const FrameView *source_frame;
static uint8_t g_binary[SCUT_IMAGE_H][(SCUT_IMAGE_W+7)/8];

static int Offset_x = 6;
static int Offset_y_crossing = 10;
static int Offset_y_roundabout = 5;

static int lx,ly,rx,ry;

/* 这些数组都放在 .bss 里，芯片只有 64 KiB SRAM（可用约 61 KiB），
 * 所以按实际取值范围选最小类型：
 *   坐标 x∈[0,187]、y∈[0,119]  -> uint8_t
 *   段方向角 -180..180          -> int16_t
 *   8 方向兼容码 0..7            -> int8_t */
static uint8_t l_points[MAX_STEP][2], r_points[MAX_STEP][2];
static int l_statics, r_statics;
static int16_t target_mid_line[LINE_LENGTH][2];
static int target_statics;
enum { FINAL_LINE_MAX = MAX_STEP };            /* 连续中线容量与参考的 final_line[MAX_STEP] 一致 */
static int16_t final_line[FINAL_LINE_MAX][2];  /* 补连续后的中线 */
static int final_statics = 0;              /* final_line 的有效点数 */

/* 参考实现里这个函数只算 min_statics，本工程的补线都直接用
 * mymin(l_statics, r_statics)，所以保留空函数方便和参考代码对照。 */
static void getmin_statics(void)
{
}

static void reset_points(void)
{
    // int i;
    // for (i = 0; i < MAX_STEP; i++) {
    //     l_points[i][0] = -1;
    //     l_points[i][1] = -1;
    //     r_points[i][0] = -1;
    //     r_points[i][1] = -1;
    //     l_points_dir[i] = -1;
    //     r_points_dir[i] = -1;
    // }
    l_statics = 0;
    r_statics = 0;
}

static void reset_lrxy(void)
{
    lx = -1;
    rx = -1;
    ly = -1;
    ry = -1;
}

static void reset_target_line(void)
{
    for(int i = 0;i<LINE_LENGTH;i++)
    {
        target_mid_line[i][0] = -1;
        target_mid_line[i][1] = -1;
    }
    target_statics = 0;
}

/**
 * @brief 大津法（Otsu）阈值。
 * @param[in] value 经验偏移量；正常传 0。
 */
static int GetThre(int value)
{
    uint16_t amount[256] = {0};          /* 计数可达 22560，不能用 unsigned char */
    int area = SCUT_IMAGE_W * SCUT_IMAGE_H;
    int area_bg = 0;
    int thre = 128;                 /* 全图同灰度时的兜底阈值 */
    float sigma_max = -1.0f;
    unsigned long total_pixel = 0;
    unsigned long sum_bg = 0;
    int x, y;

    for (y = 0; y < SCUT_IMAGE_H; y++) {
        for (x = 0; x < SCUT_IMAGE_W; x++) {
            amount[source_frame->pixels[y*source_frame->stride+x]]++;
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
    if (sigma_max < 0) return -1;
    thre = thre + value;
    if (thre < 0)   { thre = 0; }
    if (thre > 255) { thre = 255; }
    return thre;
}

/**
 * @brief 常规的二值化函数。
 * @param[in] thre 阈值
 */
static void mybinary(int threshold)
{
    memset(g_binary,0,sizeof g_binary);
    for (int y=2; y<SCUT_IMAGE_H-2; y++) {
        const uint8_t *row=source_frame->pixels+y*source_frame->stride;
        for (int x=2; x<SCUT_IMAGE_W-2; x++)
            if (row[x]>threshold)
                g_binary[y][x/8] |= (uint8_t)(1u<<(x%8));
    }
}

/* g_binary 是位压缩的（每个字节存 8 个像素），清像素必须按位清，
 * 不能像以前那样把 x 当成字节下标写 —— 那样每行只占 (W+7)/8 字节，
 * x 一超过这个范围就会写到别的行甚至数组外面（未定义行为）。 */
static void clear_binary_pixel(int x, int y)
{
    g_binary[y][x >> 3] &= (uint8_t)~(1u << (x & 7));
}

int mypadding(int pad)
{
    if(pad >= 10)
    {
        return 0;
    }
    else{
        for(int i = 0;i<pad;i++)
        {
            int top = i, bottom = SCUT_IMAGE_H - 1 - i;
            int left = i, right = SCUT_IMAGE_W - 1 - i;
            for(int x = 0;x<SCUT_IMAGE_W;x++)
            {
                clear_binary_pixel(x,top);
                clear_binary_pixel(x,bottom);
            }
            for(int y = 0;y < SCUT_IMAGE_H;y++)
            {
                clear_binary_pixel(left,y);
                clear_binary_pixel(right,y);
            }
        }
        return 1;
    }
}

/**
 * @brief 防止访问出界的一种方式。
 * @param[in] x,y 要检查的点的坐标
 */
static int is_white(int x, int y)
{
    if (x < 0 || x >= SCUT_IMAGE_W || y < 0 || y >= SCUT_IMAGE_H) {
        return 0;
    }
    return (g_binary[y][x/8] >> (x%8)) & 1u;
}

/**
 * @brief 绝对值函数
*/
static int myabs(int v)
{
    return (v < 0) ? -v : v;
}

/**
 * @brief 返回小的值
*/
static int mymin(int a,int b)
{
    return a>=b ? b : a;
}

/**
 * @brief 在某一行里找一段宽度合适的白线，作为起始行。
 *
 * 只接受宽度 3..45 且不贴左右边界的白段：
 *   - 太宽的是横向赛道/大面积反光，不是当前要跟的线；
 *   - 贴边界的段无法在白线两侧各留一个黑点作起点。
 * 在候选段里选中点离画面中心最近的一段。
 *
 * @param[in] start_y 要检查的行
 * @return 1 = 找到；0 = 本行没有合适的白段
 */
int MCenter = SCUT_IMAGE_W/2;
/* 环岛重巡线的左/右搜索中心跟着主中心走：菜单里调 MCenter 时它们一起动。 */
#define LCenter (MCenter - 10)
#define RCenter (MCenter + 10)

static int find_y_start(int start_y,int Center)
{
    int center = Center;
    int x = 0;
    int best_left = -1;
    int best_right = -1;
    int best_dist = SCUT_IMAGE_W * 2;

    if (start_y < 0 || start_y >= SCUT_IMAGE_H) {
        return 0;
    }

    while (x < SCUT_IMAGE_W) {
        int left, right, width, mid, dist;

        /* 跳过黑像素，找到一段白像素 */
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

        if (width < 3 || width > 80) {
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

    lx = best_left - 1;             /* 黑点：白线左侧 */
    ly = start_y;
    rx = best_right + 1;            /* 黑点：白线右侧 */
    ry = start_y;
    return 1;
}

/**
 * @brief 从 start_y 往上最多找 max_line 行，找到合适的起始白段。
 * @param[in] start_y 开始的行
 * @param[in] max_line 最多检查的行数
 */
static int find_start(int start_y, int max_line,int Center)
{
    int i;
    for (i = 0; i < max_line; i++) {
        int y = start_y - i;
        if (y < 0) {
            break;
        }
        if (find_y_start(y,Center)) {
            return 1;
        }
    }
    lx = ly = rx = ry = -1;
    return 0;
}

int flx = 0;
int fly = SCUT_IMAGE_H - 1;
int frx = SCUT_IMAGE_W - 1;
int fry = SCUT_IMAGE_H - 1;

int first_point_x,first_point_y;
void get_first_point(void)
{
    flx = lx;
    fly = ly;
    frx = rx;
    fry = ry;
    first_point_x = (flx + frx)/2;
    first_point_y = (fly + fry)/2;
}

void reset_first_point(void)
{
    flx = -1;
    fly = -1;
    frx = -1;
    fry = -1;
    first_point_x = -1;
    first_point_y = -1;
}

/* 8 邻域方向，按屏幕坐标顺时针排列：
 * 0=E 1=SE 2=S 3=SW 4=W 5=NW 6=N 7=NE */
static const int DIR8[8][2] = {
    { 1,  0}, { 1,  1}, { 0,  1}, {-1,  1},
    {-1,  0}, {-1, -1}, { 0, -1}, { 1, -1}
};

void put_info(int x, int y, int dir, int lr)
{
    (void)dir;                      /* 新参考实现不再保存逐步方向，段方向直接由点坐标算 */
    if (lr == 0) {
        if (l_statics >= MAX_STEP) {
            return;
        }
        l_points[l_statics][0] = x;
        l_points[l_statics][1] = y;
        l_statics++;
    } else {
        if (r_statics >= MAX_STEP) {
            return;
        }
        r_points[r_statics][0] = x;
        r_points[r_statics][1] = y;
        r_statics++;
    }
}

/**
 * @brief 沿白线边界走一步（Moore 邻域跟踪）。
 *
 * 当前点 (x,y) 是白线边界上的白点，(bx,by) 是上一步记录的黑点（回溯点）。
 * lr=0 走左边线：从回溯方向开始顺时针找下一个白点；
 * lr=1 走右边线：逆时针找。这样左右两条边会朝相反方向绕过同一个白区。
 *
 * @param[in,out] x,y  当前白点
 * @param[out]    dir  本次移动的方向索引 0..7
 * @param[in,out] bx,by 回溯点
 * @param[in]     lr   0=左边线，1=右边线
 * @return 1=走了一步；0=找不到下一个白点
 */
int one_step(int *x, int *y, int *dir, int *bx, int *by, int lr)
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
 * @brief 从底部起点同时跟踪白线的左右两条边。
 *
 * 起点由 find_start 给出：lx/rx 是白线外侧的黑点。
 * 左边界从 (lx+1,ly) 出发、以 (lx,ly) 为回溯点；
 * 右边界从 (rx-1,ry) 出发、以 (rx,ry) 为回溯点。
 * 两边各自走到图像边界、回到起点或互相交叉为止。
 *
 * @return 1 = 两边都正常结束（到边界/闭合/相遇）；0 = 起点无效或中途卡住
 */
int forward(void)
{
    int lxs, lys, lxb, lyb, ldir;
    int rxs, rys, rxb, ryb, rdir;
    int lstart_x, lstart_y, rstart_x, rstart_y;
    int ldone = 0, rdone = 0;
    int lfail = 0, rfail = 0;
    int met = 0;
    int step = 0;

    reset_points();

    if (lx < 0 || ly < 0 || rx < 0 || ry < 0) {
        return 0;
    }

    /* 白点 + 外侧黑点（回溯点） */
    lxs = lx + 1;  lys = ly;  lxb = lx;  lyb = ly;
    rxs = rx - 1;  rys = ry;  rxb = rx;  ryb = ry;

    if (lxs < 0 || lxs >= SCUT_IMAGE_W || lys >= SCUT_IMAGE_H ||
        rxs < 0 || rxs >= SCUT_IMAGE_W || rys >= SCUT_IMAGE_H) {
        return 0;
    }
    if (!is_white(lxs, lys) || !is_white(rxs, rys)) {
        return 0;
    }
    if (rxs <= lxs) {
        return 0;
    }

    lstart_x = lxs; lstart_y = lys;
    rstart_x = rxs; rstart_y = rys;
    ldir = 6;                       /* 初始朝北（DIR8[6]） */
    rdir = 6;

    put_info(lxs, lys, ldir, 0);
    put_info(rxs, rys, rdir, 1);

    while (step < MAX_STEP - 1 && (!ldone || !rdone)) {
        if (!ldone) {
            if (!one_step(&lxs, &lys, &ldir, &lxb, &lyb, 0)) {
                ldone = 1;
                lfail = 1;
            } else {
                put_info(lxs, lys, ldir, 0);
                if (lys <= 0 || lxs <= 0 || lxs >= SCUT_IMAGE_W - 1) {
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
                if (rys <= 0 || rxs <= 0 || rxs >= SCUT_IMAGE_W - 1) {
                    rdone = 1;
                } else if (rxs == rstart_x && rys == rstart_y) {
                    rdone = 1;
                }
            }
        }

        step++;

        /* 两条边交叉，说明线已经走到头/走丢，停止 */
        if (!ldone && !rdone && lxs >= rxs) {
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

/**
 * @brief 预瞄点的寻找
 * @param[in]  distance 寻找的预瞄点的距离，尽量大于两倍的路宽
 * @param[out] near_mid 近段中点（预瞄距离 1/4 处），可传 0 不要
 */
static int X1 = -1,Y1 = -1,X2 = -1,Y2 = -1;

void pred_points(int distance, TeamPixel *near_mid)
{
    if (final_statics <= 0) 
    {
        X1 = Y1 = X2 = Y2 = -1;
        if (near_mid != 0) {
            *near_mid = (TeamPixel){-1, -1};
        }
        return;
    }   
    
    int mid_x = SCUT_IMAGE_W/2;
    int mid_y = SCUT_IMAGE_H-3;
    int distance2 = distance*distance;
    int dx,dy,dist;
    int is_have = 0,index = -1;
    for(int i = 0;i<final_statics;i++)
    {
        dx = final_line[i][0] - mid_x;
        dy = final_line[i][1] - mid_y;
        dist = dx*dx+dy*dy;
        if(dist>=distance2)
        {
            is_have = 1;
            index = i;
            break;
        }
    }
    if(is_have == 0)
    {
        index = final_statics - 1;
    }
    /* 近段只取预瞄距离 1/4 处的点，转弯时远端折点不会影响近处前馈 */
    if (near_mid != 0) {
        *near_mid = (TeamPixel){final_line[index/4][0], final_line[index/4][1]};
    }
    X1 = final_line[index/2][0];
    Y1 = final_line[index/2][1];
    X2 = final_line[index][0];
    Y2 = final_line[index][1];
    // dx = target_mid_line[index][0] - mid_x;
    // dy = target_mid_line[index][1] = mid_y;
    // angle = (float)(atan2(dx,dy+theta)*180.0/3.1415926535); // 防止报错
    // target_lr = dx >= 0 ? 1 : 0; 
}

static int LR = 0;
static int out_y_lr = 0;
// static int bottom = -1;                 /* 十字路口底边 y，越大越靠下 */
// static int top    = -1;                 /* 十字路口顶边 y，越小越靠上 */
// static int cx     = -1;                 /* Y/环岛分叉点 x */
// static int cy     = -1;                 /* Y/环岛分叉点 y */
// static int elem_lr = 0;                 /* 0=左, 1=右 */
// static int elem_lr_manual = 0;          /* Y型人工给定：0=左Y, 1=右Y（只改这个） */

// static void reset_info(void)
// {
//     bottom = -1;                 /* 十字路口底边 y，越大越靠下 */
//     top    = -1;                 /* 十字路口顶边 y，越小越靠上 */
//     cx     = -1;                 /* Y/环岛分叉点 x */
//     cy     = -1;                 /* Y/环岛分叉点 y */
// }

#define LINE_SEG_STEP   10      /* 每段包含的巡线点数，按需要改 */
/* 最坏情况：MAX_STEP 个点、每 LINE_SEG_STEP 点一段。以前写死 256 段，
 * 但实际最多只有 93 段，多出来的 163*4 字节白占 SRAM。 */
#define LINE_SEG_MAX    ((MAX_STEP + LINE_SEG_STEP - 1) / LINE_SEG_STEP)

int8_t l_seg_dir[LINE_SEG_MAX];    /* 左折线每一段的方向 0..7，-1=无效 */
int8_t r_seg_dir[LINE_SEG_MAX];    /* 右折线每一段的方向 0..7，-1=无效 */
int l_seg_statics = 0;          /* 左折线实际分出来的段数 */
int r_seg_statics = 0;          /* 右折线实际分出来的段数 */

/* 实际用的"每段点数"，由 get_line_seg_dir 更新。
 * 后面要把段号换算成巡线点号（段号 × 每段点数）时用它，别再写死 LINE_SEG_STEP。 */
int g_seg_step = LINE_SEG_STEP;

/* ============ 段方向：角度 + 合并容差 ============
 * 方向不再量化成 8 个方向，而是直接存角度（度，-180..180）：
 *   0=向右(E)  +90=向下(S)  ±180=向左(W)  -90=向上(N)
 * 合并时"相邻两段的角度差 <= SEG_MERGE_ANGLE_TOL 度"就算同一方向，
 * 合并后的方向取这一组各段角度的平均（按段数加权）。
 * SEG_ANGLE_NONE 当空槽：-1 现在是合法角度（179° 附近），不能再用 -1 表示没数据。
 */
#define SEG_ANGLE_NONE        999   /* 空槽：这一段没数据（角度无定义） */
#define SEG_MERGE_ANGLE_TOL   20    /* 相邻两段角度差 <= 20° 就算同一方向（可调） */

static int16_t l_seg_angle[LINE_SEG_MAX];  /* 左折线每一段的方向角（度），SEG_ANGLE_NONE=无效 */
static int16_t r_seg_angle[LINE_SEG_MAX];  /* 右折线每一段的方向角（度） */

/* 把角度规整到 -180..180。 */
static int angle_norm(int a)
{
    while (a > 180)  { a -= 360; }
    while (a < -180) { a += 360; }
    return a;
}

/* 两个角度的夹角（0..180 度），按环形算：179° 和 -179° 只差 2°。 */
static int angle_diff(int a, int b)
{
    int d = angle_norm(a - b);
    return (d < 0) ? -d : d;
}

/* 由向量算方向角（度，-180..180）；零向量返回 SEG_ANGLE_NONE。 */
static int angle_of_vector(int vx, int vy)
{
    double ang;

    if (vx == 0 && vy == 0) {
        return SEG_ANGLE_NONE;
    }
    ang = atan2((double)vy, (double)vx) * 57.29577951308232;   /* 180/π */
    return (ang >= 0.0) ? (int)(ang + 0.5) : (int)(ang - 0.5);
}

/* 角度 → 老的 8 方向码（0=E 1=SE 2=S 3=SW 4=W 5=NW 6=N 7=NE）。 */
static int dir8_of_angle(int a)
{
    if (a == SEG_ANGLE_NONE) {
        return -1;
    }
    a = (angle_norm(a) + 360) % 360;    /* 0..359 */
    return ((a + 22) / 45) % 8;         /* 以 22.5° 为分界 */
}

/**
 * @brief 把一个方向向量量化到 8 个方向之一。
 * @param[in] vx,vy 合向量（屏幕坐标：x 向 E，y 向 S）
 * @return 0=E 1=SE 2=S 3=SW 4=W 5=NW 6=N 7=NE；向量为零（方向无定义）时返回 -1
 * @note  以 22.5° 为分界取 8 个方向里投影最大的那个（严格 8 等分，各 45°）。
 *        斜方向的单位向量 DIR8[1]=(1,1) 的模是 √2，所以乘 707/1000 ≈ 1/√2
 *        归一化后再比较，8 个方向的权重才一致；全程整数运算，不用浮点和 atan2。
 */
int dir8_of_vector(int vx, int vy)
{
    int  i;
    int  best = -1;
    long best_score = 0;

    if (vx == 0 && vy == 0) {
        return -1;
    }

    for (i = 0; i < 8; i++) {
        long dot = (long)vx * DIR8[i][0] + (long)vy * DIR8[i][1];
        long score = (i & 1) ? (dot * 707) : (dot * 1000);   /* 奇数下标是斜方向 */
        if (score > best_score) {
            best_score = score;
            best = i;
        }
    }
    return best;
}

/**
 * @brief 把一段折线按每 seg_step 个点切开，求每一段的方向角（度）。
 * @param[in]  points   折线点数组（l_points / r_points）
 * @param[in]  n        有效点数（l_statics / r_statics）
 * @param[in]  seg_step 每段多少个点，<= 0 时用 LINE_SEG_STEP
 * @param[out] out      段方向角（-180..180），out[0] 是最下面（最先走到）的一段
 * @param[in]  out_max  out 的容量，防止越界
 * @return 分出来的段数；0 = 没有点
 * @note   方向直接由"这一段的起点 → 终点"的向量算，不再量化成 8 个方向。
 *         末尾不满 seg_step 的一段也算一段（剩下几个点就用几个点）；
 *         点太少的段记为 SEG_ANGLE_NONE，out 的下标始终等于段号。
 */
int line_seg_dir(const uint8_t (*points)[2], int n, int seg_step, int16_t *out, int out_max)
{
    int seg = 0;
    int start, end, last;
    int vx, vy;

    if (points == 0 || out == 0 || out_max <= 0 || n <= 0) {
        return 0;
    }
    if (n > MAX_STEP) {
        n = MAX_STEP;               /* 防止调用方传大了越界 */
    }
    if (seg_step <= 0) {
        seg_step = LINE_SEG_STEP;
    }

    for (start = 0; start < n && seg < out_max; start += seg_step) {
        end = start + seg_step;
        if (end > n) {
            end = n;                /* 末尾不满一段，按剩下的点算 */
        }
        last = end - 1;             /* 这一段的最后一个点（end 是下一段的起点） */

        vx = 0;
        vy = 0;
        if (end - start >= 5 && last > start) {
            vx = (int)points[last][0] - (int)points[start][0];
            vy = (int)points[last][1] - (int)points[start][1];
            out[seg] = (int16_t)angle_of_vector(vx, vy);
        } else {
            out[seg] = SEG_ANGLE_NONE;
        }
        seg++;
    }

    return seg;
}

/**
 * @brief 求左右边线每一段的方向角，分别存进 l_seg_angle[] / r_seg_angle[]。
 * @param[in] seg_step 每段多少个点，<= 0 时用 LINE_SEG_STEP
 * @return 左右两边里段数较少的那个（方便按下标成对使用）
 * @note  每帧巡线之后调用一次即可。实际段数分别在 l_seg_statics / r_seg_statics；
 *        同时把角度换回 8 方向码存进 l_seg_dir[] / r_seg_dir[]，给滤波器用。
 */
int get_line_seg_dir(int seg_step)
{
    int i;

    if (seg_step <= 0) {
        seg_step = LINE_SEG_STEP;   /* 和 line_seg_dir 里的默认值保持一致 */
    }
    g_seg_step = seg_step;          /* 记下实际段长，段号↔点号换算要用 */

    l_seg_statics = line_seg_dir(l_points, l_statics, seg_step,
                                 l_seg_angle, LINE_SEG_MAX);
    r_seg_statics = line_seg_dir(r_points, r_statics, seg_step,
                                 r_seg_angle, LINE_SEG_MAX);

    /* 兼容码：滤波器还按 0..7 比较 */
    for (i = 0; i < l_seg_statics; i++) {
        l_seg_dir[i] = (int8_t)dir8_of_angle(l_seg_angle[i]);
    }
    for (i = 0; i < r_seg_statics; i++) {
        r_seg_dir[i] = (int8_t)dir8_of_angle(r_seg_angle[i]);
    }

    return mymin(l_seg_statics, r_seg_statics);
}

/* ============= 段方向滤波（众数 + 去掉没连续出现两次的值） =============
 * l_seg_dir[] / r_seg_dir[] 是每段的方向，段与段之间难免有跳变（弯道边界
 * 抖动、某段点太少等）。这里做两步滤波，结果放进 l_seg_dir_filt[] /
 * r_seg_dir_filt[]，数组长度和段数都不变，段号仍然一一对应：
 *   1) 众数滤波：以该段为中心取 LINE_FILT_WIN 个段，统计有效方向出现次数，
 *      取次数最多的那个；票数并列时保留原来的值，避免方向来回跳；
 *   2) 去掉孤立值：某段方向和前后都不一样（没连续出现两次）就认为不可信，
 *      用前一个保留的方向补上（开头没有前值时参考后一个有效值），
 *      这样不会留下空洞。
 * -1（该段没数据）不参与投票，也不会被当成方向补出去。
 */

#define LINE_FILT_WIN   5               /* 众数滤波窗口，取奇数：3 轻、5 中、7 重 */
#define LINE_FILT_MAX   LINE_SEG_MAX    /* 滤波后的数组大小（和段数组一样大） */

int8_t l_seg_dir_filt[LINE_FILT_MAX];   /* 左折线滤波后的段方向 0..7，-1=无效 */
int8_t r_seg_dir_filt[LINE_FILT_MAX];   /* 右折线滤波后的段方向 0..7，-1=无效 */
int l_seg_filt_statics = 0;             /* 左折线滤波后的段数 */
int r_seg_filt_statics = 0;             /* 右折线滤波后的段数 */

static int8_t s_seg_filt_tmp[LINE_FILT_MAX];   /* 两步滤波的中间结果 */

/**
 * @brief 众数滤波：逐段取窗口内出现次数最多的方向。
 * @param[in]  src,dst    输入/输出段方向数组
 * @param[in]  n          输入段数
 * @param[in]  dst_max    dst 的容量
 * @param[in]  win        窗口长度，<= 0 时用 LINE_FILT_WIN（奇数）
 * @return 输出段数（= n，滤波不改变段数）
 * @note   窗口边缘自动截断；整个窗口都没有有效方向时输出 -1；
 *         票数并列时保留 src[i] 本身，防止方向在 6/7 之间来回跳。
 */
int dir_mode_filter(const int8_t *src, int n, int8_t *dst, int dst_max, int win)
{
    int i, d, j;
    int half, lo, hi;
    int vote[8];
    int best, best_cnt;

    if (src == 0 || dst == 0 || dst_max <= 0 || n <= 0) {
        return 0;
    }
    if (n > LINE_SEG_MAX) {
        n = LINE_SEG_MAX;
    }
    if (n > dst_max) {
        n = dst_max;
    }
    if (win <= 0) {
        win = LINE_FILT_WIN;
    }
    half = win / 2;
    if (half < 1) {
        half = 1;               /* 至少和左右邻段比一比，否则等于没滤波 */
    }

    for (i = 0; i < n; i++) {
        lo = i - half;
        hi = i + half;
        if (lo < 0) {
            lo = 0;
        }
        if (hi > n - 1) {
            hi = n - 1;
        }

        for (d = 0; d < 8; d++) {
            vote[d] = 0;
        }
        for (j = lo; j <= hi; j++) {
            int v = src[j];
            if (v >= 0 && v < 8) {
                vote[v]++;
            }
        }

        best = -1;
        best_cnt = 0;
        for (d = 0; d < 8; d++) {
            if (vote[d] > best_cnt) {
                best_cnt = vote[d];
                best = d;
            }
        }
        if (best_cnt <= 0) {
            dst[i] = -1;        /* 整个窗口都没有有效方向 */
            continue;
        }
        if (src[i] >= 0 && src[i] < 8 && vote[src[i]] == best_cnt) {
            best = src[i];      /* 并列：保留原值 */
        }
        dst[i] = best;
    }

    return n;
}

/**
 * @brief 去掉"没有连续出现两次"的孤立值。
 * @param[in]  src,dst  输入/输出段方向数组
 * @param[in]  n        输入段数
 * @param[in]  dst_max  dst 的容量
 * @return 输出段数（= n，段号不变）
 * @note   某段和相邻段（前或后）至少有一边相同才保留；否则用前一个保留的
 *         方向补上；开头没有前值时用后一个有效值；全程没有可参考的值则为 -1。
 *         这样滤波后既没有孤立跳变，也不会出现需要再处理的空洞。
 */
int dir_drop_unrepeated(const int8_t *src, int n, int8_t *dst, int dst_max)
{
    int i, k, prev, v;

    if (src == 0 || dst == 0 || dst_max <= 0 || n <= 0) {
        return 0;
    }
    if (n > LINE_SEG_MAX) {
        n = LINE_SEG_MAX;
    }
    if (n > dst_max) {
        n = dst_max;
    }

    prev = -1;                  /* 上一个保留下来（有连续重复）的方向 */
    for (i = 0; i < n; i++) {
        v = src[i];
        if (v < 0 || v > 7) {
            dst[i] = -1;        /* 本来就没数据，保持 -1 */
            continue;
        }
        if ((i > 0 && src[i - 1] == v) || (i + 1 < n && src[i + 1] == v)) {
            dst[i] = v;         /* 前后至少有一边相同：确实连着出现，保留 */
            prev = v;
            continue;
        }
        /* 孤立值（前后都不同）：用前一个保留值补，段号不变 */
        if (prev >= 0) {
            dst[i] = prev;
        } else {
            k = i + 1;          /* 开头没有前值：参考后一个有效方向 */
            while (k < n && (src[k] < 0 || src[k] > 7)) {
                k++;
            }
            dst[i] = (k < n) ? src[k] : -1;
            if (dst[i] >= 0) {
                prev = dst[i];
            }
        }
    }

    return n;
}

/**
 * @brief 对一段段方向数组做两步滤波：先众数，再去孤立值。
 * @param[in]  src,dst  输入/输出段方向数组
 * @param[in]  n        输入段数
 * @param[in]  dst_max  dst 的容量
 * @param[in]  win      众数窗口，<= 0 时用 LINE_FILT_WIN
 * @return 输出段数（= n）
 */
int line_seg_filter(const int8_t *src, int n, int8_t *dst, int dst_max, int win)
{
    int m;

    m = dir_mode_filter(src, n, s_seg_filt_tmp, LINE_FILT_MAX, win);
    return dir_drop_unrepeated(s_seg_filt_tmp, m, dst, dst_max);
}

/**
 * @brief 对左右边线的段方向数组滤波，结果存进 l_seg_dir_filt[] / r_seg_dir_filt[]。
 * @param[in] win 众数窗口，<= 0 时用 LINE_FILT_WIN
 * @return 左右两边滤波后段数较少的那个
 * @note  调用顺序：先 get_line_seg_dir(0) 求出 l_seg_dir/r_seg_dir，
 *        再调 get_line_seg_dir_filt(0)（或直接调 get_line_seg_dir_filt(0)，
 *        它会用上一次的段数组）。滤波后的段数在 l_seg_filt_statics /
 *        r_seg_filt_statics 里，和滤波前一样，段号一一对应。
 */
int get_line_seg_dir_filt(int win)
{
    l_seg_filt_statics = line_seg_filter(l_seg_dir, l_seg_statics,
                                         l_seg_dir_filt, LINE_FILT_MAX, win);
    r_seg_filt_statics = line_seg_filter(r_seg_dir, r_seg_statics,
                                         r_seg_dir_filt, LINE_FILT_MAX, win);

    return mymin(l_seg_filt_statics, r_seg_filt_statics);
}

/* ============ 段方向压缩（按角度合并 + 删短组） ============
 * 输入是每一段的方向角（l_seg_angle / r_seg_angle）。连续的段只要和当前
 * 这一组的平均方向相差不超过 SEG_MERGE_ANGLE_TOL 度，就当成同一方向并成
 * 一组，组的方向取组内各段角度的平均（按段数加权）；一组不足 min_run 段
 * 就整组删掉。剩下的按原顺序压紧，跨过被删的短组之后方向仍相近的也并进
 * 上一组。所以 l_seg_angle_pack 里相邻两项的角度差一定 > SEG_MERGE_ANGLE_TOL。
 * l_seg_dir_pack / r_seg_dir_pack 是同一批结果换回 0..7 的兼容码。
 */

#define LINE_COMPACT_N  10      /* 压缩只处理前多少段（最下面、离车最近的那几段） */

int16_t l_seg_angle_pack[LINE_SEG_MAX]; /* 左折线合并后的方向角（度），空槽为 SEG_ANGLE_NONE */
int16_t r_seg_angle_pack[LINE_SEG_MAX]; /* 右折线合并后的方向角（度） */
int8_t l_seg_dir_pack[LINE_SEG_MAX];    /* 左折线压缩后的方向码 0..7（兼容用），空槽为 -1 */
int8_t r_seg_dir_pack[LINE_SEG_MAX];    /* 右折线压缩后的方向码 0..7（兼容用），空槽为 -1 */
int l_seg_pack_statics = 0;             /* 左折线压缩后的段数 */
int r_seg_pack_statics = 0;             /* 右折线压缩后的段数 */

int8_t l_seg_pack_start[LINE_SEG_MAX];  /* 压缩后每一项对应的原始段号（第几段） */
int8_t r_seg_pack_start[LINE_SEG_MAX];

/* 压缩后第一个折点的纵坐标（图像坐标 y，越大越靠下）；-1 = 没有折点 */
int l_first_bend_y = -1;
int r_first_bend_y = -1;

/**
 * @brief 按角度合并段方向：只处理最下面（最先走到）的前 LINE_COMPACT_N 段。
 * @param[in]  src      输入段方向角数组（SEG_ANGLE_NONE = 这一段没数据）
 * @param[in]  n        输入段数
 * @param[out] dst      合并结果（每一组的平均角度），未用到的槽位填 SEG_ANGLE_NONE
 * @param[in]  dst_max  dst 容量，写满就停
 * @param[in]  min_run  一组里至少要有几段才保留，<= 0 时用 2
 * @param[out] starts   每一项对应的原始段号（可传 0 不要），未用槽位填 -1
 * @return 合并后的组数；0 = 全被删掉或参数无效
 * @note   相邻两段的角度差 <= SEG_MERGE_ANGLE_TOL 就算同一方向；
 *         合并后的方向 = 这一组所有段角度的平均（按段数加权）。
 *         角度是环形的，比较/平均都按 ±180 跨接处理（179° 与 -179° 只差 2°）。
 *         只看前 LINE_COMPACT_N 段：巡线从下往上走，最下面几段离车最近、最可信。
 */
int line_seg_compact(const int16_t *src, int n, int16_t *dst, int dst_max,
                     int min_run, int8_t *starts)
{
    int i, k, out;
    int base, start, cnt, sum_rel, avg;
    int acc_ref, acc_sum, acc_cnt;

    if (dst == 0 || dst_max <= 0) {
        return 0;
    }
    /* 未用到的槽位先填空槽，避免残留上一帧的结果 */
    for (k = 0; k < dst_max; k++) {
        dst[k] = SEG_ANGLE_NONE;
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
        n = LINE_COMPACT_N;     /* 只合并最下面（最先走到）的 LINE_COMPACT_N 段 */
    }
    if (min_run < 1) {
        min_run = 2;            /* 默认：一组至少两段才算可信 */
    }

    out = 0;
    acc_ref = 0;
    acc_sum = 0;
    acc_cnt = 0;
    i = 0;

    while (i < n && out < dst_max) {
        if (src[i] == SEG_ANGLE_NONE) {
            i++;                            /* 这一段没数据：跳过 */
            continue;
        }

        /* 以这一段为基准，往后收集"和当前平均差 <= tol"的连续段 */
        base = src[i];
        start = i;
        cnt = 0;
        sum_rel = 0;
        while (i < n && src[i] != SEG_ANGLE_NONE) {
            if (cnt > 0) {
                avg = angle_norm(base + (sum_rel + (sum_rel >= 0 ? cnt / 2 : -cnt / 2)) / cnt);
                if (angle_diff(src[i], avg) > SEG_MERGE_ANGLE_TOL) {
                    break;
                }
            }
            sum_rel += angle_norm(src[i] - base);
            cnt++;
            i++;
        }

        if (cnt < min_run) {
            continue;                       /* 太短的一组：整组丢掉 */
        }
        avg = angle_norm(base + (sum_rel + (sum_rel >= 0 ? cnt / 2 : -cnt / 2)) / cnt);

        /* 和上一条输出方向也相近（中间可能隔着被删掉的短组）：并进上一组 */
        if (out > 0 && angle_diff(avg, acc_ref) <= SEG_MERGE_ANGLE_TOL) {
            acc_sum += angle_norm(avg - acc_ref) * cnt;
            acc_cnt += cnt;
            dst[out - 1] = (int16_t)angle_norm(acc_ref + (acc_sum + (acc_sum >= 0 ? acc_cnt / 2 : -acc_cnt / 2)) / acc_cnt);
        } else {
            dst[out] = (int16_t)avg;
            if (starts != 0) {
                starts[out] = (int8_t)start;    /* 这一组从第 start 段开始 */
            }
            acc_ref = avg;
            acc_sum = 0;
            acc_cnt = cnt;
            out++;
        }
    }

    return out;
}

/**
 * @brief 求压缩结果里"第一个折点"的纵坐标。
 * @param[in] pts    原折线的点数组（l_points / r_points）
 * @param[in] pt_cnt 原折线点数（l_statics / r_statics）
 * @param[in] starts 压缩结果的原始段号数组（l_seg_pack_start / r_seg_pack_start）
 * @param[in] cnt    压缩后的段数（l_seg_pack_statics / r_seg_pack_statics）
 * @return 折点的图像坐标 y（越大越靠下）；-1 = 不足两段方向（没有折点）
 * @note  折点就是第一段方向变成第二段方向的那个点，即 starts[1] 对应原始段的
 *        起点；段号 × g_seg_step 就得到它在原折线点列里的下标。
 */
int first_bend_y(const uint8_t (*pts)[2], int pt_cnt, const int8_t *starts, int cnt)
{
    int seg, pt;

    if (pts == 0 || starts == 0 || cnt < 2) {
        return -1;                  /* 只有一种方向，没有折点 */
    }

    seg = starts[1];
    pt = seg * g_seg_step;
    if (seg < 0 || pt < 0 || pt >= pt_cnt) {
        return -1;                  /* 段号/点号越界（数据不一致） */
    }

    return pts[pt][1];
}

/**
 * @brief 对左右边线的段方向角按角度合并，结果存进
 *        l_seg_angle_pack[] / r_seg_angle_pack[]（每一组的平均角度），
 *        同时算出压缩后第一个折点的纵坐标 l_first_bend_y / r_first_bend_y。
 * @param[in] min_run 一组至少连续几段才保留，<= 0 时用 2
 * @return 左右两边压缩后组数较少的那个
 * @note  先 get_line_seg_dir(0) 求出段方向角，再调这个函数。
 *        合并只处理前 LINE_COMPACT_N 段，压缩结果之后的槽位是 SEG_ANGLE_NONE。
 *        另外把合并后的平均角度换回 8 方向码填进 l_seg_dir_pack/r_seg_dir_pack。
 */
int get_line_seg_dir_compact(int min_run)
{
    int i;

    l_seg_pack_statics = line_seg_compact(l_seg_angle, l_seg_statics,
                                          l_seg_angle_pack, LINE_SEG_MAX,
                                          min_run, l_seg_pack_start);
    r_seg_pack_statics = line_seg_compact(r_seg_angle, r_seg_statics,
                                          r_seg_angle_pack, LINE_SEG_MAX,
                                          min_run, r_seg_pack_start);

    /* 这两个数组至少要有两个值：只有一组时（直道）第二个值不存在，
     * 就用第一个值顶上。这样下游永远能安全地读 [0] 和 [1]，算出来的转角是 0。
     * starts[1] 保持 -1，免得 first_bend_y 误判出折点。 */
    if (l_seg_pack_statics == 1) {
        l_seg_angle_pack[1] = l_seg_angle_pack[0];
        l_seg_pack_statics = 2;
    }
    if (r_seg_pack_statics == 1) {
        r_seg_angle_pack[1] = r_seg_angle_pack[0];
        r_seg_pack_statics = 2;
    }

    /* 兼容码：由合并后的平均角度换算回 0..7，其余槽位 -1 */
    for (i = 0; i < LINE_SEG_MAX; i++) {
        l_seg_dir_pack[i] = -1;
        r_seg_dir_pack[i] = -1;
    }
    for (i = 0; i < l_seg_pack_statics; i++) {
        l_seg_dir_pack[i] = (int8_t)dir8_of_angle(l_seg_angle_pack[i]);
    }
    for (i = 0; i < r_seg_pack_statics; i++) {
        r_seg_dir_pack[i] = (int8_t)dir8_of_angle(r_seg_angle_pack[i]);
    }

    /* 第一段方向变成第二段方向的位置，就是压缩后的第一个折点 */
    l_first_bend_y = first_bend_y(l_points, l_statics,
                                  l_seg_pack_start, l_seg_pack_statics);
    r_first_bend_y = first_bend_y(r_points, r_statics,
                                  r_seg_pack_start, r_seg_pack_statics);

    return mymin(l_seg_pack_statics, r_seg_pack_statics);
}


/**
 * restate 0:正常的线 1:十字路口 2: Y型 3: 环岛入口 4:环岛出口 5:Y的出口
 * reflag  0:正常的线 1:识别到路口 2:识别到Y 3
*/
int l1=200,r1=200,l2=200,r2=200;
int restate =0,reflag = 0;

void reset_restate(void)
{
    restate = 0;reflag = 0;
}

/* 环岛入口/出口的辅助判断：从下往上按等间隔采样，比较左右宽度。
 * 以最下面（离车最近）的宽度为基准，任何采样点宽度 >= 2 倍基准 → 分岔口（返回 1）。 */
#define IS_V_CNT 10
static int is_v(void)
{
    int statics, step, index, i;
    int base = 0;
    int cur_dist, vx, vy;

    if (r_statics <= 0 || l_statics <= 0) {
        return -1;
    }
    statics = mymin(l_statics, r_statics);
    step = (statics - 1) / IS_V_CNT;
    if (step < 1) {
        step = 1;
    }

    for (i = 0; i <= IS_V_CNT; i++) {
        index = i * step;
        if (index >= statics) {
            index = statics - 1;
        }
        vx = (int)l_points[index][0] - (int)r_points[index][0];
        vy = (int)l_points[index][1] - (int)r_points[index][1];
        cur_dist = vx * vx + vy * vy;

        if (i == 0) {
            base = cur_dist;
            continue;
        }
        if (base > 0 && cur_dist >= 2 * base) {
            return 1;
        }
    }
    return 0;
}

/* ---------------- 环岛状态（restate 3/4）防抖 ----------------
 * 进入 3/4 时记下帧时间；之后收到"退出"判断时：
 *   - 距进入时间 < ROUNDABOUT_QUICK_MS：说明只是闪一下，判为误识别，立即退出；
 *   - 距进入时间 >= ROUNDABOUT_QUICK_MS：必须进入满 roundabout_hold_ms
 *     （默认 1000 ms）才允许退出，否则保持 3/4。
 * roundabout_hold_ms 是全局变量，可以随时改（调大/调小/清零）。
 * 时间用帧时间 capture_ms，uint32 相减可安全跨回绕。 */
#define ROUNDABOUT_QUICK_MS 100u
int roundabout_hold_ms = 1000;
static uint32_t roundabout_enter_ms = 0;

static uint32_t roundabout_now_ms(void)
{
    return source_frame ? source_frame->capture_ms : 0u;
}

static int roundabout_exit_allowed(uint32_t now_ms)
{
    uint32_t elapsed = (uint32_t)(now_ms - roundabout_enter_ms);

    if (elapsed < ROUNDABOUT_QUICK_MS) {
        return 1;                   /* 闪一下就退出：误识别，直接放行 */
    }
    return elapsed >= (uint32_t)roundabout_hold_ms;
}

/**
 * @brief 求"从 a1 转到 a2"的旋转量，并按大小 + 正负分类。
 * @param[in] a1 起始方向角（度）
 * @param[in] a2 目标方向角（度）
 * @return 0 = 几乎没转（|旋转量| < 10°）
 *         1 = 正转（逆时针）10° ~ 50°（不含 50°）
 *         2 = 反转（顺时针）10° ~ 50°（不含 50°）
 *         3 = 正转 50° ~ 110°（含 50°、110°）
 *         4 = 反转 50° ~ 110°（含 50°、110°）
 *         5 = 正转 > 110°
 *         6 = 反转 > 110°
 *         -1 = 错误（角度没有方向）
 * @note  方向角是屏幕坐标下的 atan2(vy,vx)（0=向右、+90=向下），角度增大
 *        是顺时针，所以旋转量 = angle_norm(a1 - a2)，取"最短那一圈"。
 */
int turn_type(int a1, int a2)
{
    int rot, mag, sign;

    if (a1 == SEG_ANGLE_NONE || a2 == SEG_ANGLE_NONE) {
        return -1;                      /* 没有方向：错误 */
    }
    rot = angle_norm(a1 - a2);          /* 逆时针为正、顺时针为负 */
    if (rot > 180 || rot < -180) {
        return -1;                      /* 超过半圈：错误 */
    }
    sign = (rot > 0) ? 1 : ((rot < 0) ? -1 : 0);
    mag  = (rot < 0) ? -rot : rot;

    if (mag < 10)   { return 0; }                       /* 几乎没转 */
    if (mag < 50)   { return (sign > 0) ? 1 : 2; }      /* 10°~50° */
    if (mag <= 110) { return (sign > 0) ? 3 : 4; }      /* 50°~110° */
    return (sign > 0) ? 5 : 6;                          /* >110° */
}

/**
 * restate 0:正常的线 1:十字路口 2: Y型 3: 环岛入口 4:环岛出口 5 Y的合并 6 识别到直角弯
 * 新版用角度（turn_type）判元素；环岛 3/4 的退出仍带 100 ms / roundabout_hold_ms 防抖。
 */
void analyze_dir(void)
{
    if(restate == 0)
    {
        if(turn_type(l1,r1) == 0 && ((turn_type(l1,l2) == 3 && turn_type(r1,r2) == 3) || (turn_type(l1,l2) == 4 && turn_type(r1,r2) == 4)))
        {restate = 6;return;}
        if(turn_type(l1,r1) == 0 && turn_type(l1,l2) == 3 && turn_type(r1,r2) == 4)
        {restate = 1;return;}
        if(turn_type(l1,r1) == 0 && turn_type(l1,l2) == 1 && turn_type(r1,r2) == 2)
        {restate = 2;return;}
        if(turn_type(l1,r1) == 0 && turn_type(l1,l2) == 5 && turn_type(r1,r2) == 0)
        {LR = 0;roundabout_enter_ms = roundabout_now_ms();restate = 3;return;}
        if(turn_type(l1,r1) == 0 && turn_type(l1,l2) == 0 && turn_type(r1,r2) == 6)
        {LR = 1;roundabout_enter_ms = roundabout_now_ms();restate = 3;return;}
        if(turn_type(l1,r1) == 0 && (turn_type(l1,l2) == 1 || turn_type(l1,l2) == 3) && turn_type(r1,r2) == 6)
        {LR = 0;roundabout_enter_ms = roundabout_now_ms();restate = 4;return;}
        if(turn_type(l1,r1) == 0 && turn_type(l1,l2) == 5 && (turn_type(r1,r2) == 2 || turn_type(r1,r2) == 4))
        {LR = 1;roundabout_enter_ms = roundabout_now_ms();restate = 4;return;}
        if(turn_type(l1,r1) == 0 && turn_type(l1,l2) == 1 && (turn_type(r1,r2) == 4 || turn_type(r1,r2) == 6))
        {out_y_lr = 0;restate = 5;return;}
        if(turn_type(l1,r1) == 0 && (turn_type(l1,l2) == 3 || turn_type(l1,l2) == 5) && turn_type(r1,r2) == 2)
        {out_y_lr = 1;restate = 5;return;}
    }
    if(restate == 1 || restate == 2 || restate == 5 || restate == 6)
    {
        if(turn_type(l1,r1) == 0 && turn_type(l2,r2) == 0)
        {restate = 0;return;}
    }
    if(restate == 3 || restate == 4)
    {
        if(turn_type(l1,r1) == 0 && turn_type(l2,r2) == 0 && is_v() == 0 &&
           roundabout_exit_allowed(roundabout_now_ms()))
        {restate = 0;return;}
    }
}

void fill_Y_dir(int lr,int offsetx)
{
    int n = (lr == 0) ? l_statics : r_statics;
    if (n > LINE_LENGTH) {
        n = LINE_LENGTH;            /* target_mid_line 容量只有 LINE_LENGTH */
    }
    reset_target_line();
    if(lr == 0)
    {
        reset_target_line();
        for(int i = 0;i<n;i++)
        {
            target_mid_line[i][0] = l_points[i][0] + offsetx;
            target_mid_line[i][1] = l_points[i][1];
        }
        target_statics = n;
    }
    else{
        for(int i = 0;i<n;i++)
        {
            target_mid_line[i][0] = r_points[i][0] - offsetx;
            target_mid_line[i][1] = r_points[i][1];
        }
        target_statics = n;
    }
}

void fill_crossing_dir(int offsety)
{
    int limit = mymin(l_statics, r_statics);
    if (limit > LINE_LENGTH) {
        limit = LINE_LENGTH;
    }
    reset_target_line();
    int i = 0;
    int y_start = SCUT_IMAGE_H-3-offsety-8;
    if(l_first_bend_y !=-1)
    {
        for(i=0;i<limit;i++)
        {
            if(l_points[i][1] <= l_first_bend_y && r_points[i][1] <= r_first_bend_y){
                break;
            }
            target_mid_line[i][0] = (l_points[i][0] + r_points[i][0])/2;
            target_mid_line[i][1] = (l_points[i][1] + r_points[i][1])/2;
        }
        y_start = (l_first_bend_y + r_first_bend_y) / 2 - offsety-3;
    }
    if (find_start(y_start, 20,MCenter)) {
        forward();
        getmin_statics();          /* 这一句现在缺失，必须补 */
    } else {
        reset_points();
    }
    for(int j = 0;j<mymin(l_statics,r_statics) && i < LINE_LENGTH;j++)
    {
        target_mid_line[i][0] = (l_points[j][0] + r_points[j][0])/2;
        target_mid_line[i][1] = (l_points[j][1] + r_points[j][1])/2;
        i++;
    }
    target_statics = i;
}

void fill_roundabout_in_dir(int offsetx,int offsety)
{
    reset_target_line();
    if(LR == 0)
    {
        int i = 0;
        int start_y = SCUT_IMAGE_H-3 - offsety-5;
        if(l_first_bend_y != -1 && l_first_bend_y >= SCUT_IMAGE_H / 3)
        {
            for(i = 0;i<l_statics && i < LINE_LENGTH;i++)
            {
                if(l_points[i][1] <= l_first_bend_y)
                {break;}
                target_mid_line[i][0] = l_points[i][0] + offsetx;
                target_mid_line[i][1] = l_points[i][1];
            }
            start_y = l_first_bend_y - offsety -5 ;
        }
        if (find_start(start_y, 10,LCenter)) {
            forward();
            getmin_statics();          /* 这一句现在缺失，必须补 */
        } else {
            reset_points();
        }
        for(int j = 0;j<l_statics && i < LINE_LENGTH;j++)
        {
            target_mid_line[i][0] = l_points[j][0]+ offsetx;
            target_mid_line[i][1] = l_points[j][1];
            i++;
        }
        target_statics = i;
    }
    else{
        int i = 0;
        int start_y = SCUT_IMAGE_H-3 - offsety-5;
        if(r_first_bend_y != -1 && r_first_bend_y >= SCUT_IMAGE_H / 3)
        {
            for(i = 0;i<r_statics && i < LINE_LENGTH;i++)
            {
                if(r_points[i][1] <= r_first_bend_y)
                {break;}
                target_mid_line[i][0] = r_points[i][0] - offsetx;
                target_mid_line[i][1] = r_points[i][1];
            }
            start_y = r_first_bend_y - offsety-5;
        }
        if (find_start(start_y, 10,RCenter)) {
            forward();
            getmin_statics();          /* 这一句现在缺失，必须补 */
        } else {
            reset_points();
        }
        for(int j = 0;j<r_statics && i < LINE_LENGTH;j++)
        {
            target_mid_line[i][0] = r_points[j][0] - offsetx;
            target_mid_line[i][1] = r_points[j][1];
            i++;
        }
        target_statics = i;
    }
}

void fill_roundabout_out_dir(int offsetx,int offsety)
{
    reset_target_line();
    if(LR == 1)
    {
        int i = 0;
        int start_y = SCUT_IMAGE_H-3 - offsety-5;
        if(l_first_bend_y != -1)
        {
            for(i = 0;i<l_statics && i < LINE_LENGTH;i++)
            {
                if(l_points[i][1] <= l_first_bend_y)
                {break;}
                target_mid_line[i][0] = l_points[i][0] + offsetx;
                target_mid_line[i][1] = l_points[i][1];
            }
            start_y = l_first_bend_y - offsety-5;
        }
        if (find_start(start_y, 10,LCenter)) {
            forward();
            getmin_statics();          /* 这一句现在缺失，必须补 */
        } else {
            reset_points();
        }
        for(int j = 0;j<l_statics && i < LINE_LENGTH;j++)
        {
            target_mid_line[i][0] = l_points[j][0]+ offsetx;
            target_mid_line[i][1] = l_points[j][1];
            i++;
        }
        target_statics = i;
    }
    else{
        int i = 0;
        int start_y = SCUT_IMAGE_H-3 - offsety-5;
        if(r_first_bend_y != -1)
        {
            for(i = 0;i<r_statics && i < LINE_LENGTH;i++)
            {
                if(r_points[i][1] <= r_first_bend_y)
                {break;}
                target_mid_line[i][0] = r_points[i][0] - offsetx;
                target_mid_line[i][1] = r_points[i][1];
            }
            start_y = r_first_bend_y - offsety-5;
        }
        if (find_start(start_y, 10,RCenter)) {
            forward();
            getmin_statics();          /* 这一句现在缺失，必须补 */
        } else {
            reset_points();
        }
        for(int j = 0;j<r_statics && i < LINE_LENGTH;j++)
        {
            target_mid_line[i][0] = r_points[j][0] - offsetx;
            target_mid_line[i][1] = r_points[j][1];
            i++;
        }
        target_statics = i;
    }
}

void fill_none_dir(void)
{
    int n = mymin(l_statics, r_statics);
    if (n > LINE_LENGTH) {
        n = LINE_LENGTH;
    }
    reset_target_line();
    for(int j = 0;j<n;j++)
    {
        target_mid_line[j][0] = (l_points[j][0] + r_points[j][0])/2;
        target_mid_line[j][1] = (l_points[j][1] + r_points[j][1])/2;
    }
    target_statics = n;
}

int Y_lr = 0;

/* 第一次进入 restate=2（左 Y）时记下基准时间；之后每次重新进入 restate=2，
 * 若距基准时间超过 y_flip_gap_ms（默认 30 s，Flash 可调），就把传给
 * fill_Y_dir() 的 Y_lr 取反（0<->1），并把基准时间改成现在；
 * 30 s 内的进入不翻转，Y_lr 保持不变。
 * 时间用帧时间 capture_ms，uint32 相减可安全跨过回绕。 */
uint32_t y_flip_gap_ms = 30000u;        /* 两次方向翻转之间的最小间隔（ms），Flash 可调 */
static uint32_t y_ref_ms = 0;           /* 计时基准（帧时间 ms） */
static int y_timed = 0;                 /* 是否已经记过第一次进入的时间 */
static int last_restate = 0;            /* 上一帧的 restate，用于判断"进入" */

static void y_enter(uint32_t now_ms)
{
    if (!y_timed) {
        y_timed = 1;
        y_ref_ms = now_ms;
        return;
    }
    if ((uint32_t)(now_ms - y_ref_ms) > y_flip_gap_ms) {
        Y_lr = (Y_lr == 0) ? 1 : 0;
        y_ref_ms = now_ms;
    }
}

void update_dir_info(void)
{
    if(restate == 0)
    {
        fill_none_dir();LR=0;out_y_lr = 0;
    }
    if(restate == 1)
    {
        fill_crossing_dir(Offset_y_crossing);
    }
    if(restate == 2)
    {
        fill_Y_dir(Y_lr, Offset_x);
    }
    if(restate == 3)
    {
        fill_roundabout_in_dir(Offset_x, Offset_y_roundabout);
    }
    if(restate == 4)
    {
        fill_roundabout_out_dir(Offset_x, Offset_y_roundabout);
    }
    if(restate == 5)
    {
        fill_Y_dir(Y_lr, Offset_x);
    }
    if(restate == 6)
    {
        fill_none_dir();
    }
}

/* ========== 把 target_mid_line 补成一条连续的中线（final_line） ==========
 * target_mid_line 里可能有两种"断"：
 *   1) 线的开头不是 first_point（十字/环岛补线时会从弯点上方重新巡线，
 *      下面那一段没接上）——先把 first_point 写进去，再用直线连到线的开头；
 *   2) 中间相邻两点的间距超过 1（缺行 / 跳变）——用直线把中间的点补出来。
 * 结果放进 final_line[]，点数在 final_statics 里；补完之后相邻两点一定是
 * 8 邻接的（|dx|<=1 且 |dy|<=1），可以直接拿去算预瞄/拟合。
 */



/**
 * @brief 把一段可能间断的折线补成连续折线。
 * @param[in]  src    输入点列（target_mid_line）
 * @param[in]  n      输入点数（target_statics）
 * @param[in]  fx,fy  起始点（first_point）；任一为负表示没有起始点
 * @param[out] dst    输出点列（final_line）
 * @param[in]  dst_max dst 容量，写满就停
 * @return 输出点数
 * @note   先把 (fx,fy) 放进 dst；之后每读一个点，如果它和上一个写入的点
 *         不相邻（|dx|>1 或 |dy|>1），就先在两点之间按直线补点，再写该点。
 *         重复点会跳过，所以不管线的开头是不是 (fx,fy)，结果都是连续的。
 *         中线上坐标 < 0 的无效点会被跳过，它前后的点照样连起来。
 */
int connect_line(const int16_t (*src)[2], int n, int fx, int fy,
                 int16_t (*dst)[2], int dst_max)
{
    int i, out = 0;
    int px = 0, py = 0;         /* 上一个写进 dst 的点 */
    int have = 0;               /* dst 里是否已经有上一个点 */

    if (dst == 0 || dst_max <= 0) {
        return 0;
    }
    if (src == 0) {
        n = 0;
    }
    if (n > LINE_LENGTH) {
        n = LINE_LENGTH;
    }

    /* 起始点先放进去；线的第一个有效点会和它用直线连上 */
    if (fx >= 0 && fy >= 0) {
        dst[0][0] = fx;
        dst[0][1] = fy;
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
            continue;               /* 无效点：跳过，前后两点直接连 */
        }
        if (have && x == px && y == py) {
            continue;               /* 和上一个点重复，不写第二遍 */
        }

        if (have) {
            dx = x - px;
            dy = y - py;
            adx = (dx < 0) ? -dx : dx;
            ady = (dy < 0) ? -dy : dy;
            steps = (adx > ady) ? adx : ady;

            /* 两点不相邻：按直线补中间的点（不含两端） */
            for (t = 1; t < steps && out < dst_max; t++) {
                dst[out][0] = px + (dx * t) / steps;
                dst[out][1] = py + (dy * t) / steps;
                out++;
            }
        }

        if (out < dst_max) {
            dst[out][0] = x;
            dst[out][1] = y;
            out++;
            px = x;
            py = y;
            have = 1;
        }
    }

    return out;
}

/**
 * @brief 用 first_point 和 target_mid_line 生成连续中线 final_line[]。
 * @param[in] fx,fy 起始点（一般就是 first_point_x, first_point_y）
 * @return final_line 的点数（同时放在 final_statics 里）
 * @note   update_dir_info() 之后调用；只保证 0..final_statics-1 这些点有效。
 */
int make_final_line(int fx, int fy)
{
    final_statics = connect_line(target_mid_line, target_statics,
                                 fx, fy, final_line, FINAL_LINE_MAX);
    return final_statics;
}

/* ================= final_line 平滑 + 路径简化 =================
 * 与参考实现一致：先对 final_line 做移动平均平滑（去掉巡线抖动），
 * 再用 Opheim 算法删掉多余的点（保留拐点），最后用 connect_line 把保留点
 * 之间按直线补回连续点列。
 * 简化后点数会变少，所以"点数太少=丢线"的判断必须在平滑之前做。
 */
/* 下面三个是平滑/简化的可调参数（Flash 可调，默认 9 / 4 px / 30 px） */
int final_smooth_win = 9;          /* 移动平均窗口（奇数；< 3 不平滑） */
float opheim_tol = 4.0f;           /* 垂直偏差容差（像素） */
float opheim_max_len = 30.0f;      /* 离上一个保留点的最大距离（像素） */

static int16_t final_tmp[MAX_STEP][2];   /* 平滑 / 重连共用的临时缓冲 */

/* 点 (px,py) 到线段 (ax,ay)-(bx,by) 的距离 */
static float point_seg_dist(int px, int py, int ax, int ay, int bx, int by)
{
    float vx = (float)(bx - ax);
    float vy = (float)(by - ay);
    float wx = (float)(px - ax);
    float wy = (float)(py - ay);
    float len2 = vx * vx + vy * vy;
    float t;

    if (len2 <= 0.0f) {
        return sqrtf(wx * wx + wy * wy);
    }
    t = (wx * vx + wy * vy) / len2;
    if (t < 0.0f) { t = 0.0f; }
    if (t > 1.0f) { t = 1.0f; }
    wx -= t * vx;
    wy -= t * vy;
    return sqrtf(wx * wx + wy * wy);
}

/* 移动平均平滑：窗口 win（奇数），首尾两点不动 */
static void smooth_final_line_ma(int win)
{
    int n = final_statics;
    int half, i, k, lo, hi, c, sx, sy;

    if (n < 3 || win < 3) {
        return;
    }
    half = win / 2;

    for (i = 0; i < n; i++) {
        if (i == 0 || i == n - 1) {
            final_tmp[i][0] = final_line[i][0];
            final_tmp[i][1] = final_line[i][1];
            continue;                   /* 首尾两点不动 */
        }
        lo = i - half;
        hi = i + half;
        if (lo < 0) { lo = 0; }
        if (hi > n - 1) { hi = n - 1; }

        sx = 0;
        sy = 0;
        c = 0;
        for (k = lo; k <= hi; k++) {
            sx += final_line[k][0];
            sy += final_line[k][1];
            c++;
        }
        final_tmp[i][0] = (int16_t)((sx + c / 2) / c);   /* 四舍五入 */
        final_tmp[i][1] = (int16_t)((sy + c / 2) / c);
    }

    for (i = 0; i < n; i++) {
        final_line[i][0] = final_tmp[i][0];
        final_line[i][1] = final_tmp[i][1];
    }
}

/* Opheim 路径简化：原地修改 final_line，返回简化后的点数 */
static int opheim_simplify(float tol, float max_len)
{
    int n = final_statics;
    int out, i, j, k;
    int ax, ay, last_x, last_y;

    if (n <= 2) {
        return n;
    }

    ax = final_line[0][0];
    ay = final_line[0][1];
    out = 1;                            /* 第一点保留 */

    i = 1;
    while (i < n - 1) {
        j = i;
        while (j + 1 < n) {
            int bx = final_line[j + 1][0];
            int by = final_line[j + 1][1];
            float dx = (float)(bx - ax);
            float dy = (float)(by - ay);

            if (dx * dx + dy * dy > max_len * max_len) {
                break;                  /* 离 anchor 太远 */
            }
            for (k = i; k <= j; k++) {  /* 中间各点到 anchor→(j+1) 的偏差 */
                if (point_seg_dist(final_line[k][0], final_line[k][1],
                                   ax, ay, bx, by) > tol) {
                    break;
                }
            }
            if (k <= j) {
                break;                  /* 有中间点偏得太多，不能再往后吞 */
            }
            j++;
        }

        final_line[out][0] = final_line[j][0];
        final_line[out][1] = final_line[j][1];
        out++;
        ax = final_line[j][0];
        ay = final_line[j][1];
        i = j + 1;
    }

    /* 最后一点一定保留（如果还没保留过） */
    last_x = final_line[n - 1][0];
    last_y = final_line[n - 1][1];
    if (final_line[out - 1][0] != last_x || final_line[out - 1][1] != last_y) {
        final_line[out][0] = last_x;
        final_line[out][1] = last_y;
        out++;
    }

    return out;
}

/**
 * @brief 对 final_line 做移动平均平滑 + Opheim 路径简化（原地修改）。
 * @return 处理后的点数（同时写回 final_statics）
 */
static int smooth_final_line(void)
{
    smooth_final_line_ma(final_smooth_win);
    final_statics = opheim_simplify(opheim_tol, opheim_max_len);
    return final_statics;
}

/**
 * @brief 把简化后的 final_line 用直线重新连起来：相邻两个保留点之间按
 *        直线补点，相邻两点恢复成连续的 8 邻接点列。
 * @return 补完后的点数（同时写回 final_statics）
 */
static int connect_final_line(void)
{
    int i, n;

    n = connect_line(final_line, final_statics, -1, -1, final_tmp, MAX_STEP);
    for (i = 0; i < n; i++) {
        final_line[i][0] = final_tmp[i][0];
        final_line[i][1] = final_tmp[i][1];
    }
    final_statics = n;
    return n;
}


int px1=-1,px2=-1,px3=-1,py1=-1,py2=-1,py3=-1;
/* 上一帧的近段中点。复用上一帧时必须和 px1..py3 一起恢复，
 * 否则上层（team_vision.c）读到的是未初始化的 near_mid。 */
static int pnx=-1, pny=-1;

static void clear_last_line(void)
{
    px1 = px2 = px3 = py1 = py2 = py3 = -1;
    pnx = pny = -1;
}

int is_have_line = 0;
void get_ppoints(const TeamPixel *near_mid)
{
    px1 = first_point_x;
    px2 = X1;
    px3 = X2;
    py1 = first_point_y;
    py2 = Y1;
    py3 = Y2;
    if (near_mid != 0) {
        pnx = near_mid->x;
        pny = near_mid->y;
    }
}

void set_ppoints(TeamPixel *near_mid)
{
    first_point_x = px1;
    X1=px2;
    X2=px3;
    first_point_y=py1;
    Y1=py2;
    Y2=py3;
    if (near_mid != 0) {
        *near_mid = (TeamPixel){pnx, pny};
    }
}

void reset_XY(void)
{
    first_point_x = -1;
    X1 = -1;
    X2 = -1;
    first_point_y = -1;
    Y1 = -1;
    Y2 =-1;
}

/* ---------------- 电控接口与对外入口 ---------------- */

/* 电控接口：本帧 final_line 的前 TEAM_VISION_LINE_POINTS 个点。 */
static TeamVisionLine control_line;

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
    control_line.element = (uint8_t)restate;
    for (int i = 0; i < n; i++) {
        control_line.point[i].x = (uint8_t)final_line[i][0];
        control_line.point[i].y = (uint8_t)final_line[i][1];
    }
}

const TeamVisionLine *team_vision_line(void)
{
    return &control_line;
}

const int16_t *team_vision_path(int *count)
{
    if (!count || !is_have_line || final_statics <= 5) {
        if (count) {
            *count = 0;
        }
        return 0;
    }
    *count = final_statics;
    return &final_line[0][0];
}

void team_vision_reset(void)
{
   reset_restate();
   /* 清掉上一帧缓存：新 session 不能沿用旧位置。 */
   clear_last_line();
   is_have_line = 0;
   reset_XY();
   LR = 0;
   out_y_lr = 0;
   Y_lr = 0;
   y_timed = 0;
   y_ref_ms = 0;
   last_restate = 0;
   roundabout_enter_ms = 0;
   final_statics = 0;
   memset(&control_line, 0, sizeof control_line);
}

/* 本帧没寻到线：沿用上一帧的点、近点和 restate，只把 is_have_line 置 0。
 * 返回 0 表示还没有任何可沿用的结果（冷启动或刚 reset 过）。 */
static bool reuse_last_line(TeamPixel *near_mid)
{
    if (px1 < 0) {
        return false;
    }
    is_have_line = 0;
    set_ppoints(near_mid);
    return true;
}

bool team_vision_points(const FrameView *frame, int preview_px, TeamPixel points[3],
                        TeamPixel *near_mid, int *element, int *stage)
{
    *element = *stage = -1;
    if (near_mid != 0) {
        *near_mid = (TeamPixel){-1, -1};
    }
    if (points != 0) {
        points[0] = points[1] = points[2] = (TeamPixel){-1, -1};
    }
    reset_lrxy();
    reset_points();
    reset_XY();
    if (!frame || !frame->pixels || frame->width != APP_WIDTH ||
        frame->height != APP_HEIGHT || frame->stride < frame->width)
        return false;
    source_frame = frame;
    bool traced = false;
    int threshold = GetThre(10);
    if (threshold >= 0) {
        mybinary(threshold);
        mypadding(2);
        if (find_start(SCUT_IMAGE_H - 3, 10,MCenter)) {
            forward();
            getmin_statics();
            get_first_point();
            get_line_seg_dir(0);
            get_line_seg_dir_filt(0);
            get_line_seg_dir_compact(2);
            l1 = l_seg_angle_pack[0];
            r1 = r_seg_angle_pack[0];
            l2 = l_seg_angle_pack[1];
            r2 = r_seg_angle_pack[1];
            analyze_dir();
            if (restate == 2 && last_restate != 2) {
                /* 进入左 Y：第一次开始计时，之后每次进入比较距基准是否超过 10 s */
                y_enter(frame->capture_ms);
            }
            update_dir_info();
            make_final_line(first_point_x, first_point_y);
            if (final_statics > 5) {
                traced = true;
            } else {
                /* 没形成可用中线：本帧不算"重新寻到线"，沿用上一帧的点 */
                is_have_line = 0;
                set_ppoints(near_mid);
            }
        } else {
            /* 找不到起点：清掉本帧巡线结果，沿用上一帧的点 */
            reset_points();
            is_have_line = 0;
            set_ppoints(near_mid);
        }
    }

    if (traced) {
        /* 本帧重新寻到线：更新缓存和 restate，标志位置 1 */
        is_have_line = 1;
        /* 平滑 + 路径简化，再把保留点直线连回连续点列（和参考 camera_process 一致） */
        smooth_final_line();
        connect_final_line();
        pred_points(preview_px, near_mid);
        get_ppoints(near_mid);
    } else if (!reuse_last_line(near_mid)) {
        /* 还没有任何成功寻线的结果，没有状态可以保持 */
        last_restate = restate;
        publish_control_line();
        return false;
    }
    last_restate = restate;
    publish_control_line();
    *element = restate;
    *stage = is_have_line;
    points[0] = (TeamPixel){first_point_x, first_point_y};
    points[1] = (TeamPixel){X1, Y1};
    points[2] = (TeamPixel){X2, Y2};
    return true;
}