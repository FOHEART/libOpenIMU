/**
 * \file    libopenimu_mem.h
 * \brief   Safe memory/string helpers used by libOpenIMU | libOpenIMU 内部安全内存/字符串辅助函数
 *
 * \note    This project does not use libc memory/string routines directly.
 *          All helpers below are re-entrant by design (plain loops, no libc).
 *          本工程不直接调用 libc 内存/字符串操作函数；以下辅助函数均为显式
 *          循环实现、可重入。调用方需显式保证缓冲区长度与边界。
 */
#ifndef LIBOPENIMU_MEM_HDR_H
#define LIBOPENIMU_MEM_HDR_H

#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

/**
 * @brief Copy len bytes from src to dst (regions must not overlap) | 拷贝 len 字节（区域不可重叠）
 */
static inline void libOpenIMU_memcpy(void *dst, const void *src, size_t len)
{
    uint8_t *d = (uint8_t *)dst;
    const uint8_t *s = (const uint8_t *)src;
    size_t i;

    if ((d == NULL) || (s == NULL))
    {
        return;
    }
    for (i = 0U; i < len; i++)
    {
        d[i] = s[i];
    }
}

/**
 * @brief Copy len bytes from src to dst, overlap-safe | 拷贝 len 字节（支持区域重叠）
 */
static inline void libOpenIMU_memmove(void *dst, const void *src, size_t len)
{
    uint8_t *d = (uint8_t *)dst;
    const uint8_t *s = (const uint8_t *)src;
    size_t i;

    if ((d == NULL) || (s == NULL))
    {
        return;
    }
    if ((uintptr_t)d < (uintptr_t)s)
    {
        for (i = 0U; i < len; i++)
        {
            d[i] = s[i];
        }
    }
    else
    {
        i = len;
        while (i > 0U)
        {
            i--;
            d[i] = s[i];
        }
    }
}

/**
 * @brief Fill len bytes of dst with val | 清零/填充 len 字节
 */
static inline void libOpenIMU_memset(void *dst, int val, size_t len)
{
    uint8_t *d = (uint8_t *)dst;
    size_t i;

    if (d == NULL)
    {
        return;
    }
    for (i = 0U; i < len; i++)
    {
        d[i] = (uint8_t)val;
    }
}

/**
 * @brief Copy NUL-terminated string | 字符串拷贝（含结尾 NUL，调用方保证缓冲足够）
 */
static inline void libOpenIMU_strcpy(char *dst, const char *src)
{
    size_t i = 0U;

    if ((dst == NULL) || (src == NULL))
    {
        return;
    }
    while (src[i] != '\0')
    {
        dst[i] = src[i];
        i++;
    }
    dst[i] = '\0';
}

/**
 * @brief String length | 字符串长度
 */
static inline size_t libOpenIMU_strlen(const char *str)
{
    size_t len = 0U;

    if (str != NULL)
    {
        while (str[len] != '\0')
        {
            len++;
        }
    }
    return len;
}

/**
 * @brief Full string comparison | 全串比较（返回 0 表示相等）
 */
static inline int libOpenIMU_strcmp(const char *a, const char *b)
{
    size_t i = 0U;

    if ((a == NULL) || (b == NULL))
    {
        return (a == b) ? 0 : 1;
    }
    while ((a[i] != '\0') && (a[i] == b[i]))
    {
        i++;
    }
    return (int)((unsigned char)a[i] - (unsigned char)b[i]);
}

/**
 * @brief Compare at most len characters | 最多比较 len 个字符（返回 0 表示前缀相等）
 */
static inline int libOpenIMU_strncmp(const char *a, const char *b, size_t len)
{
    size_t i = 0U;

    if ((a == NULL) || (b == NULL))
    {
        return (a == b) ? 0 : 1;
    }
    while ((i < len) && (a[i] != '\0') && (a[i] == b[i]))
    {
        i++;
    }
    if (i == len)
    {
        return 0;
    }
    return (int)((unsigned char)a[i] - (unsigned char)b[i]);
}

/**
 * @brief Substring search (returns NULL if not found) | 子串查找（未找到返回 NULL）
 */
static inline const char *libOpenIMU_strstr(const char *haystack, const char *needle)
{
    size_t i;
    size_t j;

    if ((haystack == NULL) || (needle == NULL))
    {
        return NULL;
    }
    if (needle[0] == '\0')
    {
        return haystack;
    }
    for (i = 0U; haystack[i] != '\0'; i++)
    {
        for (j = 0U; (needle[j] != '\0') && (haystack[i + j] == needle[j]); j++)
        {
            /* 仅推进匹配 */
        }
        if (needle[j] == '\0')
        {
            return &haystack[i];
        }
    }
    return NULL;
}

#ifdef __cplusplus
}
#endif /* __cplusplus */

#endif /* LIBOPENIMU_MEM_HDR_H */
