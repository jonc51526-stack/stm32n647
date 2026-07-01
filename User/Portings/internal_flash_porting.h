#ifndef INTERNAL_FLASH_PORTING_H
#define INTERNAL_FLASH_PORTING_H

#include <stdint.h>

/* STM32F407VET6 Sector 7: 0x08060000 ~ 0x0807FFFF, size 128 KB. */
#define INTERNAL_FLASH_CONFIG_BASE_ADDR      0x08060000UL
#define INTERNAL_FLASH_CONFIG_SIZE           (128UL * 1024UL)
#define INTERNAL_FLASH_CONFIG_END_ADDR       (INTERNAL_FLASH_CONFIG_BASE_ADDR + INTERNAL_FLASH_CONFIG_SIZE)

#define INTERNAL_FLASH_PROGRAM_UNIT_SIZE     4U
#define INTERNAL_FLASH_ERASED_BYTE           0xFFU

typedef enum {
    INTERNAL_FLASH_PORTING_OK = 0,
    INTERNAL_FLASH_PORTING_ERR_NULL = -1,
    INTERNAL_FLASH_PORTING_ERR_RANGE = -2,
    INTERNAL_FLASH_PORTING_ERR_ALIGNMENT = -3,
    INTERNAL_FLASH_PORTING_ERR_NOT_ERASED = -4,
    INTERNAL_FLASH_PORTING_ERR_UNLOCK = -5,
    INTERNAL_FLASH_PORTING_ERR_ERASE = -6,
    INTERNAL_FLASH_PORTING_ERR_PROGRAM = -7,
    INTERNAL_FLASH_PORTING_ERR_VERIFY = -8,
    INTERNAL_FLASH_PORTING_ERR_LOCK = -9,
} InternalFlashPortingResult;

/**
 * @brief  读取内部 Flash 配置区数据
 * @param  offset: 配置区内偏移地址，0 表示 0x08060000
 * @param  out: 读取数据输出缓冲区
 * @param  len: 读取长度，单位为字节
 * @retval 操作结果
 */
InternalFlashPortingResult internal_flash_porting_read(
    uint32_t offset,
    void *out,
    uint32_t len);

/**
 * @brief  写入内部 Flash 配置区数据
 * @param  offset: 配置区内偏移地址，必须 4 字节对齐
 * @param  data: 待写入数据缓冲区
 * @param  len: 写入长度，单位为字节，必须 4 字节对齐
 * @retval 操作结果
 */
InternalFlashPortingResult internal_flash_porting_program(
    uint32_t offset,
    const void *data,
    uint32_t len);

/**
 * @brief  擦除内部 Flash 配置区所在 Sector
 * @retval 操作结果
 */
InternalFlashPortingResult internal_flash_porting_erase_config_sector(void);

/**
 * @brief  检查内部 Flash 配置区指定范围是否处于擦除状态
 * @param  offset: 配置区内偏移地址
 * @param  len: 检查长度，单位为字节
 * @param  is_erased: 输出检查结果，1 表示全为 0xFF，0 表示存在已写入数据
 * @retval 操作结果
 */
InternalFlashPortingResult internal_flash_porting_is_erased(
    uint32_t offset,
    uint32_t len,
    uint8_t *is_erased);

/**
 * @brief  校验内部 Flash 配置区数据是否与缓冲区一致
 * @param  offset: 配置区内偏移地址
 * @param  data: 待比较数据缓冲区
 * @param  len: 比较长度，单位为字节
 * @retval 操作结果
 */
InternalFlashPortingResult internal_flash_porting_verify(
    uint32_t offset,
    const void *data,
    uint32_t len);

#endif /* INTERNAL_FLASH_PORTING_H */
