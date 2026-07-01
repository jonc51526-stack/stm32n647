#include <ctype.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define MAX_LINE_LEN 2048
#define MAX_FLOAT_COUNT 128

static void float_to_little_endian_bytes(float value, uint8_t bytes[4])
{
    uint32_t bits = 0U;

    memcpy(&bits, &value, sizeof(bits));

    bytes[0] = (uint8_t)((bits >> 0) & 0xFFU);
    bytes[1] = (uint8_t)((bits >> 8) & 0xFFU);
    bytes[2] = (uint8_t)((bits >> 16) & 0xFFU);
    bytes[3] = (uint8_t)((bits >> 24) & 0xFFU);
}

static void print_byte4(const uint8_t bytes[4])
{
    printf("%02X %02X %02X %02X", bytes[0], bytes[1], bytes[2], bytes[3]);
}

static void print_usage(void)
{
    printf("Float32 little-endian hex tool\n");
    printf("Input float values separated by spaces, then press Enter. Input q to quit.\n");
    printf("\n");
    printf("Example:\n");
    printf("  8.1 8.0 8.1 8.0\n");
    printf("\n");
}

static int is_separator(char ch)
{
    return isspace((unsigned char)ch) || ch == ',' || ch == ';';
}

static int is_quit_line(const char *line)
{
    while (*line != '\0' && isspace((unsigned char)*line)) {
        line++;
    }

    return line[0] == 'q' || line[0] == 'Q';
}

static void print_values(const float *values, size_t value_count)
{
    uint8_t bytes[MAX_FLOAT_COUNT][4];

    printf("count:   %u float(s)\n", (unsigned int)value_count);
    printf("length:  %u payload byte(s), hex length 0x%02X\n",
           (unsigned int)(value_count * 4U),
           (unsigned int)(value_count * 4U));

    printf("values:\n");
    for (size_t i = 0U; i < value_count; i++) {
        float_to_little_endian_bytes(values[i], bytes[i]);
        printf("  %-12.7g -> ", values[i]);
        print_byte4(bytes[i]);
        printf("\n");
    }

    printf("payload: ");
    for (size_t i = 0U; i < value_count; i++) {
        if (i > 0U) {
            putchar(' ');
        }
        print_byte4(bytes[i]);
    }
    printf("\n");

    printf("length+payload: %02X ", (unsigned int)(value_count * 4U));
    for (size_t i = 0U; i < value_count; i++) {
        if (i > 0U) {
            putchar(' ');
        }
        print_byte4(bytes[i]);
    }
    printf("\n");
}

static void handle_line(char *line)
{
    float values[MAX_FLOAT_COUNT];
    size_t value_count = 0U;
    char *cursor = line;

    while (*cursor != '\0') {
        char *end = NULL;
        float value;

        while (*cursor != '\0' && is_separator(*cursor)) {
            cursor++;
        }

        if (*cursor == '\0') {
            break;
        }

        value = strtof(cursor, &end);
        if (end == cursor) {
            printf("error: invalid float near: %s\n", cursor);
            return;
        }

        if (value_count >= MAX_FLOAT_COUNT) {
            printf("error: too many float values, max is %u\n", (unsigned int)MAX_FLOAT_COUNT);
            return;
        }

        values[value_count++] = value;
        cursor = end;

        if (*cursor != '\0' && !is_separator(*cursor)) {
            printf("error: missing separator near: %s\n", cursor);
            return;
        }
    }

    if (value_count == 0U) {
        printf("error: please input at least one float value\n");
        return;
    }

    print_values(values, value_count);
}

int main(void)
{
    char line[MAX_LINE_LEN];

    if (sizeof(float) != 4U) {
        printf("error: this tool requires 32-bit float, but sizeof(float) is %u\n",
               (unsigned int)sizeof(float));
        return 1;
    }

    print_usage();

    for (;;) {
        printf("> ");
        fflush(stdout);

        if (fgets(line, sizeof(line), stdin) == NULL) {
            break;
        }

        if (is_quit_line(line)) {
            break;
        }

        handle_line(line);
        printf("\n");
    }

    return 0;
}
