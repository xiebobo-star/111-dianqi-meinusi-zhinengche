/*********************************************************************************************************************
* 基于用户提供的起终点条纹模块：保留逐行10%/90%分位阈值和新鲜帧确认，改为整块亮度差色带。
* 局部白路只用于寻找参照；色带像素直接比较原始灰度，深色/过亮均可，无需黑白交替。
* 前后白路夹住的色带优先；深色大块远边出顶部或近边出底部时，允许单侧白路支撑。
* 不依赖巡线有效性，不复制整帧，不分配动态内存，不访问电机；单色阴影仍可能与色带同形。
********************************************************************************************************************/
#include "car_finish.h"
#include <string.h>
#pragma section all "cpu0_dsram"
#if CAR_FINISH_ENABLE
#define CAR_FINISH_CENTER (MT9V03X_W/2)
typedef struct {
    uint8 center_dark, cw_l, cw_r, lane_gray;
} finish_row_stat;
static finish_row_stat finish_rows[MT9V03X_H];

/* 源模块的局部分位阈值；允许灰度221..255作为亮路参照，不引用巡线阈值。 */
static int finish_threshold(const uint8 *gray, int y)
{
    uint16 hist[32]={0};
    int x,n=0,lo=-1,hi=0;
    for(x=2;x<MT9V03X_W-2;x++) hist[gray[y*MT9V03X_W+x]>>3]++;
    for(x=0;x<32;x++) {
        n+=hist[x];
        if(lo<0 && n>=(MT9V03X_W-4)/10) lo=x*8;
        if(n>=(MT9V03X_W-4)*9/10) { hi=x*8; break; }
    }
    return hi-lo<CAR_FINISH_MIN_CONTRAST ? -1 : (hi+lo)/2;
}

/* 每行缓存含中心的连续亮段和原始均值；没有局部对比或段太窄时不作道路参照。 */
static void finish_scan_road(const uint8 *gray, int y)
{
    const uint8 *row=gray+(uint32)y*MT9V03X_W;
    finish_row_stat *n=&finish_rows[y];
    int th=finish_threshold(gray,y), l=CAR_FINISH_CENTER, r=l, x, sum=0;
    memset(n,0,sizeof(*n)); n->center_dark=1;
    if(th<0) {
        /* 纯白宽路占满一行时没有行内黑白分位差，不能沿用条纹检测的低对比直接丢弃。
         * 用整行均值作宽路参照；仍须后续跨行40级差、70%覆盖和连续多行验证。 */
        l=2; r=MT9V03X_W-3;
        for(x=l;x<=r;x++) sum+=row[x];
        if(sum/(r-l+1)<CAR_FINISH_MIN_CONTRAST) return;
        n->cw_l=(uint8)l; n->cw_r=(uint8)r;
        n->lane_gray=(uint8)(sum/(r-l+1)); n->center_dark=0;
        return;
    }
    if(row[l]<=th) return;
    while(l>2 && row[l-1]>th) l--;
    while(r<MT9V03X_W-3 && row[r+1]>th) r++;
    if(r-l+1<CAR_FINISH_ROAD_MIN_W) return;
    for(x=l;x<=r;x++) sum+=row[x];
    n->cw_l=(uint8)l; n->cw_r=(uint8)r;
    n->lane_gray=(uint8)(sum/(r-l+1)); n->center_dark=0;
}

/* 同帧选最近且支撑行最多的结果；ready仅为兼容现有调用，不再加距离门。 */
static void finish_report(car_finish_observation *out, int y, int rows, int l, int r, int gap, int path)
{
    if(!out->visible || y>out->y || (y==out->y && rows>out->rows)) {
        out->visible=out->ready=1; out->y=(uint8)y; out->rows=(uint8)rows;
        out->left=(uint8)l; out->right=(uint8)r;
        out->cut_pct=(uint8)(gap<0?0:gap); out->path=(uint8)path;
    }
}

/* 原始灰度均值，返回 0..255；左右端均包含，不经过巡线的白色上下限。 */
static int finish_gray_mean(const uint8 *gray, int y, int left, int right)
{
    const uint8 *row = gray + (uint32)y * MT9V03X_W;
    int x, sum = 0;
    for(x = left; x <= right; x ++) { sum += row[x]; }
    return sum / (right - left + 1);
}

/* 白路只用于寻找参照：连续两行都有同一条路，且灰度接近基准。
 * y、dir 是像素行及朝带外方向；返回 1 表示参照可信，0 表示无路或亮度不稳定。 */
static uint8 finish_gray_reference(int y, int dir,
                                   int left, int right, int mean)
{
    int k, previous = -1;
    for(k = 0; k < 2; k ++)
    {
        int yy = y + dir * k, l, r, w, overlap, gap, current;
        const finish_row_stat *n;
        if(yy < CAR_FINISH_Y_MIN || yy >= MT9V03X_H) { return 0; }
        n = &finish_rows[yy];
        if(n->center_dark || !n->cw_l) { return 0; }
        l = n->cw_l; r = n->cw_r; w = r - l + 1;
        if(w < CAR_FINISH_ROAD_MIN_W || w * 5 < (right - left + 1) * 2) { return 0; }
        overlap = ((r < right) ? r : right) - ((l > left) ? l : left) + 1;
        if(overlap * 100 < w * CAR_FINISH_BAND_COVER) { return 0; }
        current = n->lane_gray;
        if(previous >= 0)
        {
            gap = current - previous;
            if(gap < 0) { gap = -gap; }
            if(gap > CAR_FINISH_MIN_CONTRAST / 4) { return 0; }
        }
        previous = current;
        gap = current - mean;
        if(gap < 0) { gap = -gap; }
        if(gap > CAR_FINISH_MIN_CONTRAST / 2) { return 0; }
    }
    return 1;
}

/* 检查一行在预计道路宽度内是否形成同向亮度差：sign=-1 暗带，+1 亮带。
 * 至少 BAND_COVER% 像素相差 MIN_CONTRAST 灰度级；不让一个黑点拉低整行平均值。 */
static uint8 finish_gray_cover(const uint8 *gray, int y, int left, int right,
                               int mean, int sign)
{
    const uint8 *row = gray + (uint32)y * MT9V03X_W;
    int x, count = 0;
    for(x = left; x <= right; x ++)
    {
        if(((int)row[x] - mean) * sign >= CAR_FINISH_MIN_CONTRAST) { count ++; }
    }
    return (uint8)(count * 100 >= (right - left + 1) * CAR_FINISH_BAND_COVER);
}

/* 色带检测：前后白路 -> 中间宽色带 -> 本帧命中。只按灰度，不识别蓝色本身。
 * 先找近侧白路及突变，再找远侧同亮度白路；两侧边界线性插值得到带内道路宽度，
 * 因而窄道、透视收窄及厚色带不依赖整幅白色比例。色带不经过巡线 TH/WHITE_MAX 分类。
 * 每行必须同向覆盖足够路宽；没有两侧参照、只有斑点、渐变或断头路均不报终点。 */
static void finish_gray_band(const uint8 *gray, car_finish_observation *out)
{
    int bottom;
    for(bottom = CAR_FINISH_Y_MIN; bottom <= CAR_FINISH_Y_MAX; bottom += CAR_FINISH_ROW_STEP)
    {
        int left = 0, right = 0, mean = 0, sign = 1, far_y, min_far, near_y, found = 0;
        /* 斜放/褶皱使边缘几行只有部分路宽被盖住，允许越过少量过渡行找完整白路。 */
        for(near_y = bottom + 1; near_y <= bottom + 1 + CAR_FINISH_BAND_EDGE_SEARCH; near_y ++)
        {
            const finish_row_stat *near;
            if(near_y >= MT9V03X_H - 1) { break; }
            near = &finish_rows[near_y];
            if(near->center_dark || !near->cw_l) { continue; }
            left = near->cw_l; right = near->cw_r;
            if(right - left + 1 < CAR_FINISH_ROAD_MIN_W) { continue; }
            mean = near->lane_gray;
            if(!finish_gray_reference(near_y, 1, left, right, mean)) { continue; }
            sign = (finish_gray_mean(gray, bottom, left, right) < mean) ? -1 : 1;
            if(!finish_gray_cover(gray, bottom, left, right, mean, sign)) { continue; }
            found = 1;
            break;
        }
        if(!found) { continue; }
        if(near_y > bottom + 1 &&
           finish_gray_cover(gray, bottom + 1, left, right, mean, sign)) { continue; }

        min_far = bottom - CAR_FINISH_BAND_MAX_ROWS;
        if(min_far < CAR_FINISH_Y_MIN + 1) { min_far = CAR_FINISH_Y_MIN + 1; }
        for(far_y = bottom - 1; far_y >= min_far; far_y --)
        {
            int yy, good = 1, far_mean, span, rows = 0;
            const finish_row_stat *far = &finish_rows[far_y];
            if(!finish_gray_reference(far_y, -1, left, right, mean)) { continue; }
            if(bottom - far_y < CAR_FINISH_MIN_ROWS) { break; }
            far_mean = far->lane_gray;
            span = near_y - far_y;
            for(yy = far_y + 1; yy <= bottom; yy ++)
            {
                int dy = yy - far_y;
                int l = (int)far->cw_l + (left - (int)far->cw_l) * dy / span;
                int r = (int)far->cw_r + (right - (int)far->cw_r) * dy / span;
                int ref = far_mean + (mean - far_mean) * dy / span;
                if(!finish_gray_cover(gray, yy, l, r, ref, sign))
                {
                    if(rows == 0 && yy - far_y <= CAR_FINISH_BAND_EDGE_SEARCH) { continue; }
                    good = 0; break;
                }
                rows ++;
            }
            if(good && rows >= CAR_FINISH_MIN_ROWS)
            {
                int gap = (finish_gray_mean(gray, bottom, left, right) - mean) * sign;
                finish_report(out, bottom, rows, left, right, gap * 100 / 255, 1);
            }
            break;      /* 第一段白路就是远侧参照，不能跨过它把多个斑块拼成厚带 */
        }
    }
}

/* 前方深色色带的远边已出画面上沿：只看得见靠车一侧的白路也能确认。
 * near_y 是靠车侧两行稳定亮路；沿这条路宽向上至少4行大灰度差，并持续到检测区上沿。
 * 不把未知远边硬限制成70行厚度；斜边最多跳过4个过渡行，其余任何不满足行立即否决。
 * 该形状也可能是同形的道路尽头或强阴影，灰度本身不能保证区分。 */
static void finish_front_band(const uint8 *gray, car_finish_observation *out)
{
    int near_y;
    for(near_y=CAR_FINISH_Y_MIN+CAR_FINISH_MIN_ROWS; near_y<MT9V03X_H-1; near_y++) {
        const finish_row_stat *near=&finish_rows[near_y];
        int l=near->cw_l, r=near->cw_r, mean=near->lane_gray;
        int yy, rows=0, bottom=0, good=1;
        if(near->center_dark || !l) continue;
        if(!finish_gray_reference(near_y,1,l,r,mean)) continue;
        for(yy=near_y-1; yy>=CAR_FINISH_Y_MIN; yy--) {
            if(!finish_gray_cover(gray,yy,l,r,mean,-1)) {
                if(!rows && near_y-yy<=CAR_FINISH_BAND_EDGE_SEARCH) continue;
                good=0; break;
            }
            if(!rows) bottom=yy;
            rows++;
        }
        if(good && rows>=CAR_FINISH_MIN_ROWS) {
            int gap=mean-finish_gray_mean(gray,bottom,l,r);
            finish_report(out,bottom,rows,l,r,gap*100/255,3);
        }
    }
}

/* 深色色带近边已出底边：用上方连续白路作参照，至少MIN_ROWS行大亮度差一直延伸到119行。
 * 保留源模块允许单侧道路支撑的思路；整幅无路、单条黑缝和小斑块不满足。
 * 只有上侧参照时无法单凭灰度区分同形的道路断口/强阴影，需实车验证。 */
static void finish_bottom_band(const uint8 *gray, car_finish_observation *out)
{
    int bottom=MT9V03X_H-1, far_y, min_far=bottom-CAR_FINISH_BAND_MAX_ROWS;
    if(min_far<CAR_FINISH_Y_MIN+1) min_far=CAR_FINISH_Y_MIN+1;
    for(far_y=bottom-CAR_FINISH_MIN_ROWS; far_y>=min_far; far_y--) {
        const finish_row_stat *far=&finish_rows[far_y];
        int mean, sign, yy, rows=0, good=1, l=far->cw_l, r=far->cw_r;
        if(far->center_dark || !l) continue;
        mean=far->lane_gray;
        if(!finish_gray_reference(far_y,-1,l,r,mean)) continue;
        sign=finish_gray_mean(gray,bottom,l,r)<mean?-1:1;
        if(sign != -1 || !finish_gray_cover(gray,bottom,l,r,mean,sign)) continue;
        for(yy=far_y+1;yy<=bottom;yy++) {
            if(!finish_gray_cover(gray,yy,l,r,mean,sign)) {
                if(!rows && yy-far_y<=CAR_FINISH_BAND_EDGE_SEARCH) continue;
                good=0; break;
            }
            rows++;
        }
        if(good && rows>=CAR_FINISH_MIN_ROWS) {
            int gap=(finish_gray_mean(gray,bottom,l,r)-mean)*sign;
            finish_report(out,bottom,rows,l,r,gap*100/255,2);
            return;
        }
    }
}
#endif

/* 完整稳定灰度快照进、单帧色带结果出；不得传入已二值化的预览缓冲。 */
void car_finish_detect(const uint8 *gray, car_finish_observation *out)
{
    memset(out,0,sizeof(*out));
#if CAR_FINISH_ENABLE
    {
        int y;
        for(y=CAR_FINISH_Y_MIN;y<MT9V03X_H;y++) finish_scan_road(gray,y);
        finish_gray_band(gray,out);
        if(!out->visible) finish_front_band(gray,out);
        if(!out->visible) finish_bottom_band(gray,out);
    }
#else
    (void)gray;
#endif
}

/* 沿用源模块成功启动后复位；不再设置额外的启动屏蔽时间。 */
void car_finish_reset(car_finish_state *s, uint32 now)
{
    memset(s,0,sizeof(*s)); s->start_ms=now; s->gate=CAR_FINISH_GATE_IDLE;
}

/* 源模块的时间戳、断帧和连续帧规则；按用户要求首次确认即进入停车锁存。
 * 返回1只发生在进入BRAKE的这一帧；BRAKE/DONE均不得自动重新启动车辆。 */
uint8 car_finish_update(car_finish_state *s, uint8 visible, uint32 capture_ms)
{
#if CAR_FINISH_ENABLE
    uint8 gap=0;
    if((int32)(capture_ms-s->start_ms)<0) {
        s->gate=CAR_FINISH_GATE_PRE; return 0;
    }
    if(s->seen && capture_ms==s->frame_ms) {
        s->gate=CAR_FINISH_GATE_DUP; return 0;
    }
    if(s->seen && (int32)(capture_ms-s->frame_ms)<0) {
        s->gate=CAR_FINISH_GATE_BACK; return 0;
    }
    if(s->seen && capture_ms-s->frame_ms>CAR_FINISH_FRAME_MS) {
        s->on_frames=s->off_frames=0; gap=1;
    }
    s->frame_ms=capture_ms; s->seen=1; s->visible=(visible!=0);
    if(visible) {
        s->off_frames=0;
        if(s->on_frames<255) s->on_frames++;
    } else {
        s->on_frames=0;
        if(s->off_frames<255) s->off_frames++;
    }
    s->gate=!visible?CAR_FINISH_GATE_WAIT:(gap?CAR_FINISH_GATE_GAP:CAR_FINISH_GATE_COUNT);
    switch(s->phase) {
    case CAR_FINISH_WAIT:
        if(s->on_frames>=CAR_FINISH_ON_FRAMES) {
            s->phase=CAR_FINISH_BRAKE; s->gate=CAR_FINISH_GATE_STOP; return 1;
        }
        break;
    case CAR_FINISH_BRAKE:
        if(s->off_frames>=CAR_FINISH_OFF_FRAMES) s->phase=CAR_FINISH_DONE;
        s->gate=CAR_FINISH_GATE_HOLD;
        break;
    default: s->gate=CAR_FINISH_GATE_HOLD; break;
    }
#else
    (void)visible; (void)capture_ms; s->gate=CAR_FINISH_GATE_OFF;
#endif
    return 0;
}

/* 未知枚举显示ERR，诊断字符串最长5字符，适合21字符屏幕行。 */
const char *car_finish_gate_name(uint8 gate)
{
    switch(gate) {
    case CAR_FINISH_GATE_WAIT: return "WAIT";
    case CAR_FINISH_GATE_COUNT: return "COUNT";
    case CAR_FINISH_GATE_PRE: return "PRE";
    case CAR_FINISH_GATE_DUP: return "DUP";
    case CAR_FINISH_GATE_BACK: return "BACK";
    case CAR_FINISH_GATE_GAP: return "GAP";
    case CAR_FINISH_GATE_STALE: return "STALE";
    case CAR_FINISH_GATE_IDLE: return "IDLE";
    case CAR_FINISH_GATE_STOP: return "STOP";
    case CAR_FINISH_GATE_HOLD: return "HOLD";
    case CAR_FINISH_GATE_OFF: return "OFF";
    case CAR_FINISH_GATE_DRY: return "DRY";
    default: return "ERR";
    }
}
#pragma section all restore
