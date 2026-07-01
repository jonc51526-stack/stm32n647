#ifndef FILTERING_H
#define FILTERING_H


/* --------- 中值滤波 ---------- */
#define MID_AVG_SIZE 7  // 滤波窗口大小（奇数）
typedef struct {
    float dataBuf[MID_AVG_SIZE];  // 采样数据区
    int index;                     // 循环队列队尾下标
} mid_avg_filter_t;
void filtering_utils_mid_avg_init(mid_avg_filter_t *f);
float filtering_utils_mid_avg_apply(mid_avg_filter_t *f, const float data);  // 中值滤波函数

/* --------- 滑动均值滤波 ---------- */
#define SLID_WINDOW_SIZE 4  // 滑动窗口大小
typedef struct {
    float dataBuf[SLID_WINDOW_SIZE];  // 采样数据区
    int index;                         // 循环队列队尾下标
    int size;                          // 当前窗口内有效元素个数
} slid_avg_filter_t;
void filtering_utils_slid_avg_init(slid_avg_filter_t *f);
float filtering_utils_slid_avg_apply(slid_avg_filter_t *f, const float data);  // 滑动均值滤波函数

/* --------- 一阶低通滤波 ---------- */
#define FIRST_ORDER_FILTER_ALPHA 0.1f  // 滤波系数
typedef struct {
    float last_output;  // 上次滤波输出
} first_order_filter_t;
void filtering_utils_first_order_init(first_order_filter_t *f);
float filtering_utils_first_order_apply(first_order_filter_t *f, const float data);  // 一阶低通滤波函数

#endif /* __FILTERING_H__ */
