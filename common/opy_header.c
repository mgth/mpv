/*
 * This file is part of mpv.
 *
 * mpv is free software; you can redistribute it and/or
 * modify it under the terms of the GNU Lesser General Public
 * License as published by the Free Software Foundation; either
 * version 2.1 of the License, or (at your option) any later version.
 *
 * mpv is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU Lesser General Public License for more details.
 *
 * You should have received a copy of the GNU Lesser General Public
 * License along with mpv.  If not, see <http://www.gnu.org/licenses/>.
 */

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "common/common.h"
#include "mpv_talloc.h"
#include "opy_header.h"

enum {
    BLOCK_HEAD = 1,
    BLOCK_PROGRAMME = 2,
    BLOCK_MOTION = 4,
    BLOCK_CURVES = 6,
};

// The highest level that a presentation may claim; a decoder refuses the others.
#define MAX_LEVEL 3

// The sample rates that a stream may have.
#define MIN_RATE 8000
#define MAX_RATE 192000

// The most samples in a unit.
#define MAX_UNIT 960000

// The rest of some data. Once a read has failed, all that follow fail too.
struct reader {
    bstr left;
    bool failed;
};

static bstr read_bytes(struct reader *r, uint64_t len)
{
    if (r->failed || len > r->left.len) {
        r->failed = true;
        r->left = (bstr){0};
        return (bstr){0};
    }
    bstr res = bstr_splice(r->left, 0, len);
    r->left = bstr_cut(r->left, len);
    return res;
}

// Seven bits per byte, least significant first; nine bytes at most.
static uint64_t read_uv(struct reader *r)
{
    uint64_t v = 0;
    for (int n = 0; n < 9; n++) {
        bstr byte = read_bytes(r, 1);
        if (!byte.len)
            return 0;
        v |= (uint64_t)(byte.start[0] & 0x7f) << (7 * n);
        if (!(byte.start[0] & 0x80))
            return v;
    }
    r->failed = true;
    return 0;
}

// Something that comes after its length in bytes.
static bstr read_sized(struct reader *r)
{
    return read_bytes(r, read_uv(r));
}

static bstr read_text(struct reader *r)
{
    bstr text = read_sized(r);
    if (bstr_validate_utf8(text) < 0)
        r->failed = true;
    return text;
}

// A count, then as many items after their lengths. Each takes a byte at least, so a
// false count ends with the data.
static void skip_list(struct reader *r)
{
    for (uint64_t n = read_uv(r); n > 0 && !r->failed; n--)
        read_sized(r);
}

static uint16_t crc16(bstr data)
{
    uint16_t crc = 0xffff;
    for (size_t n = 0; n < data.len; n++) {
        crc ^= data.start[n] << 8;
        for (int bit = 0; bit < 8; bit++)
            crc = crc & 0x8000 ? (crc << 1) ^ 0x1021 : crc << 1;
    }
    return crc;
}

struct block {
    uint64_t type;
    bstr payload;
    bstr whole;         // all of its bytes, the check included
    bool good;          // the check is right
};

static struct block read_block(struct reader *r)
{
    struct block b = {.whole = r->left};
    b.type = read_uv(r);
    b.payload = read_sized(r);
    bstr check = read_bytes(r, 2);
    if (r->failed)
        return (struct block){0};
    b.whole.len = check.start + check.len - b.whole.start;
    b.good = crc16(bstr_splice(b.whole, 0, b.whole.len - 2)) ==
             (check.start[0] | check.start[1] << 8);
    return b;
}

// The values of a HEAD block that are of use here, whatever they are.
struct head {
    uint64_t rate;
    uint64_t unit_size;
};

// Return the number of elements that a HEAD block states, 0 if it is not usable.
static int read_head(bstr payload, struct head *head)
{
    struct reader r = {payload};
    bstr version = read_bytes(&r, 1);
    if (!version.len || version.start[0] != 1)
        return 0;
    read_uv(&r);                // tools
    head->rate = read_uv(&r);
    read_uv(&r);                // bit_depth
    head->unit_size = read_uv(&r);
    // block_size, step_size, total, largest_unit
    for (int n = 0; n < 4; n++)
        read_uv(&r);
    uint64_t elements = read_uv(&r);
    return r.failed || elements > 255 ? 0 : elements;
}

// Read all of a presentation: one that is not valid must not get lost because
// another one is chosen, since a decoder has to refuse the stream then.
static bool read_presentation(bstr data, int elements, struct opy_presentation *p)
{
    struct reader r = {data};
    bool seen[255] = {0};
    p->name = read_text(&r);
    p->language = read_text(&r);
    for (uint64_t n = read_uv(&r); n > 0 && !r.failed; n--) {
        uint64_t element = read_uv(&r);
        if (element >= elements || seen[element])
            return false;
        seen[element] = true;
    }
    // The measurements: kind, value.
    for (uint64_t n = read_uv(&r); n > 0 && !r.failed; n--) {
        read_uv(&r);
        read_uv(&r);
    }
    // The level that it claims, which may be left out. Other fields may follow.
    if (r.left.len && read_uv(&r) > MAX_LEVEL)
        return false;
    return !r.failed;
}

// Read "OPY1" and the HEAD block, as read_head() does.
static int read_start(struct reader *r, struct head *res)
{
    if (!bstr_equals0(read_bytes(r, 4), "OPY1"))
        return 0;
    struct block head = read_block(r);
    if (head.type != BLOCK_HEAD || !head.good)
        return 0;
    return read_head(head.payload, res);
}

bool opy_get_format(bstr header, struct opy_format *format)
{
    struct head head;
    if (!read_start(&(struct reader){header}, &head) ||
        head.rate < MIN_RATE || head.rate > MAX_RATE ||
        head.unit_size < 1 || head.unit_size > MAX_UNIT)
        return false;
    *format = (struct opy_format){head.rate, head.unit_size};
    return true;
}

struct layout {
    bstr programme;     // the PROGRAMME block
    bstr payload;       // its payload
    bstr list;          // in it: the number of presentations, and each of them
    int num;
    // One presentation: the one with the index asked for.
    bstr item;          // with its length
};

// Find the presentations. If list is not NULL, append them to it.
static bool read_header(void *talloc_ctx, bstr header, int index,
                        struct layout *l, struct opy_presentation **list)
{
    *l = (struct layout){0};
    struct reader r = {header};
    struct head head;
    int elements = read_start(&r, &head);
    if (!elements)
        return false;

    while (r.left.len) {
        struct block b = read_block(&r);
        // An unknown type is skipped if it is even. HEAD, UNIT and AUDIO are odd.
        if (r.failed || !b.good || (b.type & 1) || b.type == BLOCK_MOTION ||
            b.type == BLOCK_CURVES)
            return false;
        if (b.type == BLOCK_PROGRAMME) {
            if (l->programme.len)
                return false;
            l->programme = b.whole;
            l->payload = b.payload;
        }
    }
    if (!l->programme.len)
        return false;

    r = (struct reader){l->payload};
    read_text(&r);              // tool
    for (int n = 0; n < 3; n++)
        read_uv(&r);            // start, frame rate
    skip_list(&r);              // grids
    for (int n = 0; n < elements; n++)
        read_sized(&r);
    skip_list(&r);              // groups

    l->list = r.left;
    uint64_t num = read_uv(&r);
    if (r.failed || num < 1 || num > OPY_MAX_PRESENTATIONS)
        return false;
    for (int n = 0; n < num; n++) {
        bstr item = r.left;
        struct opy_presentation p;
        bstr data = read_sized(&r);
        if (r.failed || !read_presentation(data, elements, &p))
            return false;
        item.len -= r.left.len;
        if (n == index)
            l->item = item;
        if (list)
            MP_TARRAY_APPEND(talloc_ctx, *list, l->num, p);
    }
    l->num = num;
    l->list.len -= r.left.len;
    return true;
}

int opy_get_presentations(void *talloc_ctx, bstr header,
                          struct opy_presentation **list)
{
    struct layout l;
    *list = NULL;
    if (read_header(talloc_ctx, header, -1, &l, list))
        return l.num;
    TA_FREEP(list);
    return 0;
}

static void append_uv(void *talloc_ctx, bstr *dst, uint64_t v)
{
    do {
        uint8_t byte = (v & 0x7f) | (v > 0x7f ? 0x80 : 0);
        bstr_xappend(talloc_ctx, dst, (bstr){&byte, 1});
        v >>= 7;
    } while (v);
}

bstr opy_select_presentation(void *talloc_ctx, bstr header, int index)
{
    struct layout l;
    if (!read_header(NULL, header, index, &l, NULL) || !l.item.len)
        return (bstr){0};

    bstr before = {l.payload.start, l.list.start - l.payload.start};
    bstr after = bstr_cut(l.payload, before.len + l.list.len);

    bstr res = {0};
    bstr_xappend(talloc_ctx, &res,
                 (bstr){header.start, l.programme.start - header.start});
    size_t start = res.len;
    append_uv(talloc_ctx, &res, BLOCK_PROGRAMME);
    append_uv(talloc_ctx, &res, before.len + 1 + l.item.len + after.len);
    bstr_xappend(talloc_ctx, &res, before);
    append_uv(talloc_ctx, &res, 1);
    bstr_xappend(talloc_ctx, &res, l.item);
    bstr_xappend(talloc_ctx, &res, after);
    uint16_t crc = crc16(bstr_cut(res, start));
    bstr_xappend(talloc_ctx, &res, (bstr){(uint8_t[]){crc & 0xff, crc >> 8}, 2});
    size_t end = l.programme.start + l.programme.len - header.start;
    bstr_xappend(talloc_ctx, &res, bstr_cut(header, end));
    return res;
}
