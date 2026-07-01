#include "internal_flash_porting.h"

#include "stm32f4xx_hal.h"

#include <string.h>

#define INTERNAL_FLASH_CONFIG_SECTOR         FLASH_SECTOR_7
#define INTERNAL_FLASH_CONFIG_VOLTAGE_RANGE  FLASH_VOLTAGE_RANGE_3

/**
 * @brief  将配置区偏移地址转换为内部 Flash 绝对地址
 * @param  offset: 配置区内偏移地址
 * @retval 内部 Flash 绝对地址
 */
static uint32_t internal_flash_porting_offset_to_addr(uint32_t offset)
{
    return INTERNAL_FLASH_CONFIG_BASE_ADDR + offset;
}

/**
 * @brief  检查配置区访问范围是否合法
 * @param  offset: 配置区内偏移地址
 * @param  len: 访问长度，单位为字节
 * @retval 1 表示合法，0 表示非法
 */
static uint8_t internal_flash_porting_is_range_valid(uint32_t offset, uint32_t len)
{
    // 先判断 offset，避免下面的减法发生无效范围计算。
    if (offset > INTERNAL_FLASH_CONFIG_SIZE) {
        return 0U;
    }

    // 使用减法判断，避免 offset + len 发生整数溢出。
    if (len > (INTERNAL_FLASH_CONFIG_SIZE - offset)) {
        return 0U;
    }

    return 1U;
}

/**
 * @brief  检查写入参数是否满足 4 字节对齐
 * @param  offset: 配置区内偏移地址
 * @param  len: 写入长度，单位为字节
 * @retval 1 表示满足对齐要求，0 表示不满足
 */
static uint8_t internal_flash_porting_is_program_aligned(uint32_t offset, uint32_t len)
{
    if ((offset % INTERNAL_FLASH_PROGRAM_UNIT_SIZE) != 0U) {
        return 0U;
    }

    if ((len % INTERNAL_FLASH_PROGRAM_UNIT_SIZE) != 0U) {
        return 0U;
    }

    return 1U;
}

/**
 * @brief  清除内部 Flash 操作错误标志
 * @retval 无
 */
static void internal_flash_porting_clear_flags(void)
{
    uint32_t flags = FLASH_FLAG_EOP
                   | FLASH_FLAG_OPERR
                   | FLASH_FLAG_WRPERR
                   | FLASH_FLAG_PGAERR
                   | FLASH_FLAG_PGPERR
                   | FLASH_FLAG_PGSERR;

#ifdef FLASH_FLAG_RDERR
    flags |= FLASH_FLAG_RDERR;
#endif

    __HAL_FLASH_CLEAR_FLAG(flags);
}

/**
 * @brief  检查目标区域是否允许直接编程
 * @param  offset: 配置区内偏移地址，必须 4 字节对齐
 * @param  data: 待写入数据缓冲区
 * @param  len: 写入长度，单位为字节，必须 4 字节对齐
 * @retval 操作结果
 */
static InternalFlashPortingResult internal_flash_porting_check_program_allowed(
    uint32_t offset,
    const void *data,
    uint32_t len)
{
    const uint8_t *data_bytes = (const uint8_t *)data;

    for (uint32_t i = 0U; i < len; i += INTERNAL_FLASH_PROGRAM_UNIT_SIZE) {
        uint32_t old_word;
        uint32_t new_word;
        uint32_t addr = internal_flash_porting_offset_to_addr(offset + i);

        // 使用 memcpy 读取待写入 word，避免 data 指针未 4 字节对齐时直接解引用。
        memcpy(&new_word, &data_bytes[i], sizeof(new_word));
        old_word = *(const volatile uint32_t *)(uintptr_t)addr;

        // Flash 编程只能把 bit 从 1 写成 0，不能把 0 直接写回 1。
        if ((old_word & new_word) != new_word) {
            return INTERNAL_FLASH_PORTING_ERR_NOT_ERASED;
        }
    }

    return INTERNAL_FLASH_PORTING_OK;
}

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
    uint32_t len)
{
    if (len == 0U) {
        return INTERNAL_FLASH_PORTING_OK;
    }

    if (out == NULL) {
        return INTERNAL_FLASH_PORTING_ERR_NULL;
    }

    if (internal_flash_porting_is_range_valid(offset, len) == 0U) {
        return INTERNAL_FLASH_PORTING_ERR_RANGE;
    }

    // Flash 映射到 CPU 地址空间，读取时直接拷贝即可，不需要 HAL。
    memcpy(out, (const void *)(uintptr_t)internal_flash_porting_offset_to_addr(offset), len);
    return INTERNAL_FLASH_PORTING_OK;
}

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
    uint32_t len)
{
    const uint8_t *data_bytes = (const uint8_t *)data;
    InternalFlashPortingResult result;

    if (len == 0U) {
        return INTERNAL_FLASH_PORTING_OK;
    }

    if (data == NULL) {
        return INTERNAL_FLASH_PORTING_ERR_NULL;
    }

    if (internal_flash_porting_is_range_valid(offset, len) == 0U) {
        return INTERNAL_FLASH_PORTING_ERR_RANGE;
    }

    if (internal_flash_porting_is_program_aligned(offset, len) == 0U) {
        return INTERNAL_FLASH_PORTING_ERR_ALIGNMENT;
    }

    result = internal_flash_porting_check_program_allowed(offset, data, len);
    if (result != INTERNAL_FLASH_PORTING_OK) {
        return result;
    }

    if (HAL_FLASH_Unlock() != HAL_OK) {
        return INTERNAL_FLASH_PORTING_ERR_UNLOCK;
    }

    internal_flash_porting_clear_flags();

    for (uint32_t i = 0U; i < len; i += INTERNAL_FLASH_PROGRAM_UNIT_SIZE) {
        uint32_t word;
        uint32_t addr = internal_flash_porting_offset_to_addr(offset + i);

        // 按 32-bit word 写入，适配 F407 在 2.7V~3.6V 下的常用编程方式。
        memcpy(&word, &data_bytes[i], sizeof(word));
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, addr, (uint64_t)word) != HAL_OK) {
            (void)HAL_FLASH_Lock();
            return INTERNAL_FLASH_PORTING_ERR_PROGRAM;
        }
    }

    if (HAL_FLASH_Lock() != HAL_OK) {
        return INTERNAL_FLASH_PORTING_ERR_LOCK;
    }

    // 写完后回读校验，避免 HAL 返回成功但实际数据不一致。
    return internal_flash_porting_verify(offset, data, len);
}

/**
 * @brief  擦除内部 Flash 配置区所在 Sector
 * @retval 操作结果
 */
InternalFlashPortingResult internal_flash_porting_erase_config_sector(void)
{
    FLASH_EraseInitTypeDef erase_init;
    uint32_t sector_error = 0xFFFFFFFFU;
    uint8_t is_erased = 0U;
    InternalFlashPortingResult result;

    memset(&erase_init, 0, sizeof(erase_init));
    erase_init.TypeErase = FLASH_TYPEERASE_SECTORS;
    erase_init.Sector = INTERNAL_FLASH_CONFIG_SECTOR;
    erase_init.NbSectors = 1U;
    erase_init.VoltageRange = INTERNAL_FLASH_CONFIG_VOLTAGE_RANGE;

    if (HAL_FLASH_Unlock() != HAL_OK) {
        return INTERNAL_FLASH_PORTING_ERR_UNLOCK;
    }

    internal_flash_porting_clear_flags();

    // 只擦除固定的配置区 Sector，避免上层传错 sector 破坏程序区。
    if (HAL_FLASHEx_Erase(&erase_init, &sector_error) != HAL_OK ||
        sector_error != 0xFFFFFFFFU) {
        (void)HAL_FLASH_Lock();
        return INTERNAL_FLASH_PORTING_ERR_ERASE;
    }

    if (HAL_FLASH_Lock() != HAL_OK) {
        return INTERNAL_FLASH_PORTING_ERR_LOCK;
    }

    // 擦除后确认整个配置区是否已经恢复为 0xFF。
    result = internal_flash_porting_is_erased(
        0U,
        INTERNAL_FLASH_CONFIG_SIZE,
        &is_erased);
    if (result != INTERNAL_FLASH_PORTING_OK) {
        return result;
    }

    if (is_erased == 0U) {
        return INTERNAL_FLASH_PORTING_ERR_VERIFY;
    }

    return INTERNAL_FLASH_PORTING_OK;
}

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
    uint8_t *is_erased)
{
    const uint8_t *flash_ptr;

    if (is_erased == NULL) {
        return INTERNAL_FLASH_PORTING_ERR_NULL;
    }

    if (internal_flash_porting_is_range_valid(offset, len) == 0U) {
        return INTERNAL_FLASH_PORTING_ERR_RANGE;
    }

    *is_erased = 1U;
    flash_ptr = (const uint8_t *)(uintptr_t)internal_flash_porting_offset_to_addr(offset);

    // 逐字节检查是否全为擦除态 0xFF。
    for (uint32_t i = 0U; i < len; i++) {
        if (flash_ptr[i] != INTERNAL_FLASH_ERASED_BYTE) {
            *is_erased = 0U;
            break;
        }
    }

    return INTERNAL_FLASH_PORTING_OK;
}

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
    uint32_t len)
{
    const uint8_t *flash_ptr;
    const uint8_t *data_bytes = (const uint8_t *)data;

    if (len == 0U) {
        return INTERNAL_FLASH_PORTING_OK;
    }

    if (data == NULL) {
        return INTERNAL_FLASH_PORTING_ERR_NULL;
    }

    if (internal_flash_porting_is_range_valid(offset, len) == 0U) {
        return INTERNAL_FLASH_PORTING_ERR_RANGE;
    }

    flash_ptr = (const uint8_t *)(uintptr_t)internal_flash_porting_offset_to_addr(offset);

    // 逐字节比对，确保写入后的 Flash 内容与源数据完全一致。
    for (uint32_t i = 0U; i < len; i++) {
        if (flash_ptr[i] != data_bytes[i]) {
            return INTERNAL_FLASH_PORTING_ERR_VERIFY;
        }
    }

    return INTERNAL_FLASH_PORTING_OK;
}
