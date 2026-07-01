#include <ctype.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define PACKET_HEAD1 0xAAU
#define PACKET_HEAD2 0xBBU
#define MAX_LINE_LEN 2048
#define MAX_BYTES 512

static uint8_t calc_checksum(const uint8_t *bytes, size_t len)
{
    unsigned int sum = 0U;

    for (size_t i = 0U; i < len; i++) {
        sum += bytes[i];
    }

    return (uint8_t)(sum & 0xFFU);
}

static int parse_hex_token(const char *token, uint8_t *out_byte)
{
    char *end = NULL;
    long value;

    if (token == NULL || token[0] == '\0' || out_byte == NULL) {
        return 0;
    }

    value = strtol(token, &end, 16);
    if (*end != '\0' || value < 0L || value > 255L) {
        return 0;
    }

    *out_byte = (uint8_t)value;
    return 1;
}

static int parse_hex_bytes(char *line, uint8_t *bytes, size_t *byte_count)
{
    static const char *delims = " \t\r\n,;:";
    char *token = strtok(line, delims);
    size_t count = 0U;

    while (token != NULL) {
        if (count >= MAX_BYTES) {
            return 0;
        }

        if (!parse_hex_token(token, &bytes[count])) {
            return 0;
        }

        count++;
        token = strtok(NULL, delims);
    }

    *byte_count = count;
    return 1;
}

static void print_hex_line(const uint8_t *bytes, size_t len)
{
    for (size_t i = 0U; i < len; i++) {
        if (i > 0U) {
            putchar(' ');
        }
        printf("%02X", bytes[i]);
    }
    putchar('\n');
}

static void print_usage(void)
{
    printf("Packet checksum tool\n");
    printf("Input hex bytes, then press Enter. Input q to quit.\n");
    printf("\n");
    printf("Supported formats:\n");
    printf("  AA BB cmd length payload...    append checksum directly\n");
    printf("  cmd length payload...          auto prepend AA BB\n");
    printf("  p cmd payload...               auto prepend AA BB and auto calculate length\n");
    printf("\n");
    printf("Examples:\n");
    printf("  AA BB 02 04 00 00 80 3F\n");
    printf("  02 04 00 00 80 3F\n");
    printf("  p 02 00 00 80 3F\n");
    printf("\n");
}

static void report_length_status(const uint8_t *frame, size_t frame_len)
{
    size_t payload_len;
    size_t expected_without_checksum;
    size_t expected_with_checksum;

    if (frame_len < 4U) {
        printf("error: frame must contain at least AA BB cmd length\n");
        return;
    }

    payload_len = frame[3];
    expected_without_checksum = 4U + payload_len;
    expected_with_checksum = expected_without_checksum + 1U;

    if (frame_len == expected_with_checksum) {
        printf("note: input looks like it already has checksum; the last byte will be replaced.\n");
        return;
    }

    if (frame_len != expected_without_checksum) {
        printf("warning: length field is 0x%02X, but payload byte count looks like %u.\n",
               frame[3],
               (unsigned int)((frame_len > 4U) ? (frame_len - 4U) : 0U));
        printf("warning: checksum is still calculated from the bytes currently shown before checksum.\n");
    }
}

static void output_completed_frame(uint8_t *frame, size_t frame_len_without_checksum)
{
    uint8_t checksum = calc_checksum(frame, frame_len_without_checksum);

    frame[frame_len_without_checksum] = checksum;

    printf("checksum: 0x%02X\n", checksum);
    printf("frame:    ");
    print_hex_line(frame, frame_len_without_checksum + 1U);
    printf("bytes:    %u\n", (unsigned int)(frame_len_without_checksum + 1U));
}

static void handle_payload_mode(char *line_after_p)
{
    uint8_t parsed[MAX_BYTES];
    uint8_t frame[MAX_BYTES];
    size_t parsed_len = 0U;
    size_t payload_len;
    char *trimmed = line_after_p;

    while (*trimmed != '\0' && isspace((unsigned char)*trimmed)) {
        trimmed++;
    }

    if (!parse_hex_bytes(trimmed, parsed, &parsed_len) || parsed_len < 1U) {
        printf("error: payload mode needs: p cmd payload...\n");
        return;
    }

    payload_len = parsed_len - 1U;
    if (payload_len > 255U) {
        printf("error: payload length is bigger than 255 bytes\n");
        return;
    }

    frame[0] = (uint8_t)PACKET_HEAD1;
    frame[1] = (uint8_t)PACKET_HEAD2;
    frame[2] = parsed[0];
    frame[3] = (uint8_t)payload_len;
    if (payload_len > 0U) {
        memcpy(&frame[4], &parsed[1], payload_len);
    }

    output_completed_frame(frame, 4U + payload_len);
}

static void handle_frame_mode(char *line)
{
    uint8_t parsed[MAX_BYTES];
    uint8_t frame[MAX_BYTES];
    size_t parsed_len = 0U;
    size_t frame_len = 0U;
    size_t expected_without_checksum;
    size_t expected_with_checksum;

    if (!parse_hex_bytes(line, parsed, &parsed_len) || parsed_len == 0U) {
        printf("error: please input hex bytes like: AA BB 02 04 00 00 80 3F\n");
        return;
    }

    if (parsed_len >= 2U && parsed[0] == PACKET_HEAD1 && parsed[1] == PACKET_HEAD2) {
        memcpy(frame, parsed, parsed_len);
        frame_len = parsed_len;
    } else {
        if (parsed_len + 2U >= MAX_BYTES) {
            printf("error: input is too long\n");
            return;
        }
        frame[0] = (uint8_t)PACKET_HEAD1;
        frame[1] = (uint8_t)PACKET_HEAD2;
        memcpy(&frame[2], parsed, parsed_len);
        frame_len = parsed_len + 2U;
    }

    if (frame_len < 4U) {
        printf("error: input must contain cmd and length\n");
        return;
    }

    report_length_status(frame, frame_len);

    expected_without_checksum = 4U + frame[3];
    expected_with_checksum = expected_without_checksum + 1U;
    if (frame_len == expected_with_checksum) {
        frame_len = expected_without_checksum;
    }

    if (frame_len + 1U > MAX_BYTES) {
        printf("error: frame is too long\n");
        return;
    }

    output_completed_frame(frame, frame_len);
}

static int is_quit_line(const char *line)
{
    while (*line != '\0' && isspace((unsigned char)*line)) {
        line++;
    }

    return line[0] == 'q' || line[0] == 'Q';
}

int main(void)
{
    char line[MAX_LINE_LEN];
    char *input;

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

        input = line;
        while (*input != '\0' && isspace((unsigned char)*input)) {
            input++;
        }

        if (input[0] == 'p' || input[0] == 'P') {
            handle_payload_mode(&input[1]);
        } else {
            handle_frame_mode(input);
        }

        printf("\n");
    }

    return 0;
}
