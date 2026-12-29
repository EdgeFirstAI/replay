// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Au-Zone Technologies Inc.

// Decoder functions of libvideostream without a decoder. Each call is written
// to the file named by STUB_LOG. Creating a decoder takes 1.5 s, and
// each decode call takes 100 ms until the decoder gets its first key frame.

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

static int decoder;
static int has_key_frame;

static void
write_log(const char* call, const char* detail, unsigned int number)
{
    FILE* log = fopen(getenv("STUB_LOG"), "a");
    fprintf(log, "%s %s %u\n", call, detail, number);
    fclose(log);
}

void*
vsl_decoder_create_ex(uint32_t codec, int fps, uint32_t backend)
{
    (void) codec;
    (void) fps;
    const char* device = getenv("VSL_V4L2_DECODER_DEV");
    write_log("create", device && *device ? device : "-", backend);
    if (getenv("STUB_FAILS")) { return NULL; }
    usleep(1500 * 1000);
    has_key_frame = 0;
    return &decoder;
}

// Consumes the data, except for a last byte 0xEE.
int
vsl_decode_frame(void*         dec,
                 const void*   data,
                 unsigned int  length,
                 size_t*       used,
                 void**        frame)
{
    (void) dec;
    const uint8_t* bytes = data;
    const char*    kind  = "other";
    if (length > 4 && !memcmp(bytes, "\0\0\0\1", 4)) {
        kind = (bytes[4] & 0x1f) == 7 ? "key" : "delta";
    }
    write_log("decode", kind, length);
    if (!strcmp(kind, "key")) { has_key_frame = 1; }
    if (!has_key_frame) { usleep(100 * 1000); }
    *used  = bytes[length - 1] == 0xEE ? length - 1 : length;
    *frame = NULL;
    return 0;
}

int
vsl_decoder_release(void* dec)
{
    (void) dec;
    write_log("release", "-", 0);
    return 0;
}
