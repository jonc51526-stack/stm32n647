#include "filtering.h"

#include <stddef.h>

void filtering_utils_mid_avg_init(mid_avg_filter_t *f)
{
    if (f == NULL) {
        return;
    }

    for (int i = 0; i < MID_AVG_SIZE; i++) {
        f->dataBuf[i] = 0.0f;
    }
    f->index = 0;
}

/*
 * 函数名: filtering_utils_mid_avg_apply
 * 参数: f - 中值滤波器状态指针
 * 参数: data - 待滤波数据
 * 描述: 中值滤波函数（冒泡排序取中值）
 */
float filtering_utils_mid_avg_apply(mid_avg_filter_t *f, const float data)
{
    if (f == NULL) {
        return data;
    }

    float tem;
    int i, j;
    mid_avg_filter_t f_tmp;  // 临时副本，用于排序

    // 采用循环队列形式将最新数据入队
    f->dataBuf[f->index] = data;
    f->index = (f->index + 1) % MID_AVG_SIZE;

    // 采用冒泡法将滤波器内数据升序排序
    f_tmp = *f; // 复制一份数据进行排序，避免修改原始数据顺序
    for (i = 0; i < MID_AVG_SIZE - 1; i++) {
        int count = 0;
        for (j = 0; j < MID_AVG_SIZE - 1 - i; j++) {
            if (f_tmp.dataBuf[j] > f_tmp.dataBuf[j + 1]) {
                tem = f_tmp.dataBuf[j];
                f_tmp.dataBuf[j] = f_tmp.dataBuf[j + 1];
                f_tmp.dataBuf[j + 1] = tem;
                count = 1;
            }
        }
        if (count == 0)  // 如果某一趟没有交换位置，说明已经排好序，直接退出
            break;
    }
    // 取中值
    if (MID_AVG_SIZE % 2 == 0) {
        return (f_tmp.dataBuf[MID_AVG_SIZE / 2] + f_tmp.dataBuf[(MID_AVG_SIZE / 2) - 1]) / 2;
    }
    return f_tmp.dataBuf[(MID_AVG_SIZE - 1) / 2];
}

void filtering_utils_slid_avg_init(slid_avg_filter_t *f)
{
    if (f == NULL) {
        return;
    }

    for (int i = 0; i < SLID_WINDOW_SIZE; i++) {
        f->dataBuf[i] = 0.0f;
    }
    f->index = 0;
    f->size = 0;
}

/*
 * 函数名: filtering_utils_slid_avg_apply
 * 参数: f - 滑动均值滤波器状态指针
 * 参数: data - 待滤波数据
 * 描述: 滑动均值滤波函数
 */
float filtering_utils_slid_avg_apply(slid_avg_filter_t *f, const float data)
{
    if (f == NULL) {
        return data;
    }

    double tem = 0;

    // 采用循环队列形式将最新数据入队
    f->dataBuf[f->index] = data;
    f->index = (f->index + 1) % SLID_WINDOW_SIZE;
    if (f->size < SLID_WINDOW_SIZE)
        f->size += 1;

    // 取平均
    for (int i = 0; i < f->size; i++) {
        tem += f->dataBuf[i];
    }
    tem /= f->size;
    return (float)tem;
}

void filtering_utils_first_order_init(first_order_filter_t *f)
{
    if (f == NULL) {
        return;
    }

    f->last_output = 0.0f;
}

/*
 * 函数名: filtering_utils_first_order_apply
 * 参数: f - 一阶低通滤波器状态指针
 * 参数: data - 待滤波数据
 * 描述: 一阶低通滤波函数
 */
float filtering_utils_first_order_apply(first_order_filter_t *f, const float data)
{
    if (f == NULL) {
        return data;
    }

    f->last_output =
        FIRST_ORDER_FILTER_ALPHA * data
        + (1 - FIRST_ORDER_FILTER_ALPHA) * f->last_output;
    return f->last_output;
}
