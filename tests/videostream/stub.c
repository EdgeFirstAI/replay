// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Au-Zone Technologies Inc.

// Decoder functions of libvideostream without a decoder. Each call is written
// to the file named by STUB_LOG. Creating a decoder takes 1.5 s, and each
// decode call takes 100 ms until the decoder gets its first key frame.
//
// STUB_CREATE_FAILS: number of times that no decoder can be created
// STUB_FAIL_AT:      decode call from which the first decoder fails
// STUB_FAIL_MS:      time that each of these failed calls takes
// STUB_HOLD:         number of pictures that stay in the decoder
// STUB_HOLD_MORE_FROM: picture from which one more stays in the decoder
// STUB_LOSE:         picture that is never returned
// STUB_LOSE_EVERY:   pictures divisible by this number are never returned
// STUB_SKIP_FROM:    picture from which none is returned until a key frame
// STUB_SILENT:       the first decoder returns no pictures
//
// The width of a picture is the byte before the last one of its data.

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#define MAX_PICTURES 256

static int decoder;
static int created;
static int calls;
static int has_key_frame;
static int pictures[MAX_PICTURES];
static int first_picture;
static int end_picture;

static int
setting(const char* name)
{
    const char* value = getenv(name);
    return value ? atoi(value) : 0;
}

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
    if (created++ < setting("STUB_CREATE_FAILS")) { return NULL; }
    usleep(1500 * 1000);
    calls         = 0;
    has_key_frame = 0;
    first_picture = end_picture = 0;
    return &decoder;
}

static int
is_lost(int picture, const char* kind)
{
    static int skips;
    if (getenv("STUB_SKIP_FROM")) {
        if (picture == setting("STUB_SKIP_FROM")) { skips = 1; }
        if (!strcmp(kind, "key")) { skips = 0; }
    }
    int every = setting("STUB_LOSE_EVERY");
    return skips || (every && picture % every == 0) ||
           (getenv("STUB_LOSE") && picture == setting("STUB_LOSE"));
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
    *used  = 0;
    *frame = NULL;
    calls++;
    if (created == 1 && setting("STUB_FAIL_AT") &&
        calls >= setting("STUB_FAIL_AT")) {
        write_log("error", kind, length);
        usleep(setting("STUB_FAIL_MS") * 1000);
        return 1;
    }

    write_log("decode", kind, length);
    if (!strcmp(kind, "key")) { has_key_frame = 1; }
    if (!has_key_frame) { usleep(100 * 1000); }
    *used = bytes[length - 1] == 0xEE ? length - 1 : length;

    if (created == 1 && setting("STUB_SILENT")) { return 0; }
    if (strcmp(kind, "other") && !is_lost(bytes[length - 2], kind)) {
        pictures[end_picture++ % MAX_PICTURES] = bytes[length - 2];
    }
    static int more;
    if (getenv("STUB_HOLD_MORE_FROM") && strcmp(kind, "other") &&
        bytes[length - 2] == setting("STUB_HOLD_MORE_FROM")) {
        more = 1;
    }
    if (end_picture - first_picture <= setting("STUB_HOLD") + more) { return 0; }
    *frame = &pictures[first_picture++ % MAX_PICTURES];
    return 4;
}

int
vsl_decoder_release(void* dec)
{
    (void) dec;
    write_log("release", "-", 0);
    return 0;
}

void
vsl_frame_release(void* frame)
{
    (void) frame;
}

int
vsl_frame_handle(const void* frame)
{
    (void) frame;
    return 0;
}

int
vsl_frame_width(const void* frame)
{
    return *(const int*) frame;
}

int
vsl_frame_height(const void* frame)
{
    (void) frame;
    return 2;
}

int
vsl_frame_stride(const void* frame)
{
    (void) frame;
    return 256;
}

uint32_t
vsl_frame_fourcc(const void* frame)
{
    (void) frame;
    return 'N' | 'V' << 8 | '1' << 16 | '2' << 24;
}
