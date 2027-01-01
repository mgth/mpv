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

#include <string.h>

#include "common/common.h"
#include "common/opy_header.h"
#include "mpv_talloc.h"
#include "test_utils.h"

static uint16_t crc16(bstr data)
{
    uint16_t crc = 0xffff;
    for (size_t n = 0; n < data.len; n++) {
        for (int bit = 7; bit >= 0; bit--) {
            bool out = crc >> 15 ^ (data.start[n] >> bit & 1);
            crc = (uint16_t)(crc << 1) ^ (out ? 0x1021 : 0);
        }
    }
    return crc;
}

static void add(bstr *dst, const char *bytes, size_t len)
{
    bstr_xappend(NULL, dst, (bstr){(void *)bytes, len});
}

#define ADD(dst, bytes) add(dst, bytes, sizeof(bytes) - 1)

// Append data after its length.
static void add_sized(bstr *dst, bstr data)
{
    assert_true(data.len < 1 << 14);
    if (data.len > 127) {
        add(dst, (char[]){data.len | 0x80, data.len >> 7}, 2);
    } else {
        add(dst, (char[]){data.len}, 1);
    }
    bstr_xappend(NULL, dst, data);
}

static void add_block(bstr *dst, char type, bstr payload)
{
    size_t start = dst->len;
    add(dst, &type, 1);
    add_sized(dst, payload);
    uint16_t crc = crc16(bstr_cut(*dst, start));
    add(dst, (char[]){crc, crc >> 8}, 2);
}

// A presentation: name, language, two elements, one measurement.
#define FR "\x04" "Fran" "\x05" "fr-CA" "\x02\x00\x01" "\x01\x00\x05"
#define EN "\x02" "En"   "\x02" "en"    "\x02\x00\x02" "\x00"
#define DE "\x00"        "\x00"         "\x01\x01"     "\x00"

// The payload of PROGRAMME, for three elements.
static bstr programme(const char *count, size_t count_len, const bstr *items, int num)
{
    bstr p = {0};
    ADD(&p, "\x04tool" "\x05" "\x00\x00");                  // start, frame rate
    ADD(&p, "\x01" "\x07" "\x00\x01\x01\x01\x01\x01\x01");  // a grid
    for (int n = 0; n < 3; n++)
        ADD(&p, "\x05" "\x00\x00\x00\x02\x00");             // an element
    ADD(&p, "\x01" "\x07" "\x01\x00\x00\x00\x00\x01\x02");  // a group
    add(&p, count, count_len);
    for (int n = 0; n < num; n++)
        add_sized(&p, items[n]);
    ADD(&p, "\x00" "later");                                // sources, new fields
    return p;
}

static const char head[] = "\x01\x00\x80\xf7\x02\x18\x80\xf7\x02\xc0\x25\xa0\x01"
                           "\x00\x00\x03\x00\x01\x02\x00\x00";

static bstr header(bstr payload)
{
    bstr h = {0};
    ADD(&h, "OPY1");
    add_block(&h, 1, (bstr){(void *)head, sizeof(head) - 1});
    add_block(&h, 2, payload);
    add_block(&h, 20, bstr0("to be skipped"));
    return h;
}

#define ITEM(s) ((bstr){(unsigned char *)(s), sizeof(s) - 1})
#define LIST(count, ...) programme(count, sizeof(count) - 1, (bstr[]){__VA_ARGS__}, \
                                   MP_ARRAY_SIZE(((bstr[]){__VA_ARGS__})))

// Read a header from memory of its exact size, so that tools see a read past it.
static int count(bstr h)
{
    void *ctx = talloc_new(NULL);
    bstr copy = {talloc_memdup(ctx, h.start, h.len), h.len};
    struct opy_presentation *list;
    int num = opy_get_presentations(ctx, copy, &list);
    assert_true(!num == !list);
    for (int n = 0; n < num; n++) {
        assert_true(bstr_validate_utf8(list[n].name) == 0);
        assert_true(bstr_validate_utf8(list[n].language) == 0);
    }
    for (int n = -1; n < num + 1; n++) {
        bstr one = opy_select_presentation(ctx, copy, n);
        assert_int_equal(one.len > 0, n >= 0 && n < num);
    }
    talloc_free(ctx);
    return num;
}

static int count_payload(bstr payload)
{
    bstr h = header(payload);
    int num = count(h);
    talloc_free(h.start);
    talloc_free(payload.start);
    return num;
}

static void test_format(void)
{
    const struct { bstr rate, unit; int rate_is, unit_is; } heads[] = {
        // 0, 0: refused
        {ITEM("\x80\xf7\x02"), ITEM("\xc0\xbb\x01"),  48000, 24000},
        {ITEM("\xc4\xd8\x02"), ITEM("\x01"),          44100, 1},
        {ITEM("\xc0\x3e"),     ITEM("\x80\xcc\x3a"),  8000,  960000},
        {ITEM("\x80\xdc\x0b"), ITEM("\x81\xcc\x3a"),  0,     0},
        {ITEM("\x80\xdc\x0b"), ITEM("\x00"),          0,     0},
        {ITEM("\x80\xdc\x0b"), ITEM("\x01"),          192000, 1},
        {ITEM("\x81\xdc\x0b"), ITEM("\x01"),          0,     0},
        {ITEM("\xbf\x3e"),     ITEM("\x01"),          0,     0},
        {ITEM("\x00"),         ITEM("\x01"),          0,     0},
        {ITEM("\x80\xf7\x82\x80\x80\x80\x80\x80\x01"), ITEM("\x01"), 0, 0},
    };
    for (int n = 0; n < MP_ARRAY_SIZE(heads); n++) {
        bstr payload = {0};
        add(&payload, head, 2);                             // version, tools
        bstr_xappend(NULL, &payload, heads[n].rate);
        add(&payload, head + 5, 1);                         // bit depth
        bstr_xappend(NULL, &payload, heads[n].unit);
        add(&payload, head + 9, sizeof(head) - 1 - 9);      // the rest
        bstr h = {0};
        ADD(&h, "OPY1");
        add_block(&h, 1, payload);
        struct opy_format format = {0};
        assert_int_equal(opy_get_format(h, &format), heads[n].rate_is > 0);
        assert_int_equal(format.sample_rate, heads[n].rate_is);
        assert_int_equal(format.unit_size, heads[n].unit_is);
        h.start[h.len - 1] ^= 1;
        assert_false(opy_get_format(h, &format));
        h.start[h.len - 1] ^= 1;
        for (size_t len = 0; len < h.len; len++)
            assert_false(opy_get_format(bstr_splice(h, 0, len), &format));
        talloc_free(h.start);
        talloc_free(payload.start);
    }
}

static void test_choice(void)
{
    bstr items[] = {ITEM(FR), ITEM(EN), ITEM(DE)};
    bstr p = programme("\x03", 1, items, 3);
    bstr h = header(p);

    struct opy_presentation *list;
    assert_int_equal(opy_get_presentations(NULL, h, &list), 3);
    assert_true(bstr_equals0(list[0].name, "Fran"));
    assert_true(bstr_equals0(list[0].language, "fr-CA"));
    assert_true(bstr_equals0(list[1].name, "En"));
    assert_true(bstr_equals0(list[1].language, "en"));
    assert_true(!list[2].name.len && !list[2].language.len);
    talloc_free(list);

    for (int n = 0; n < 3; n++) {
        // Exactly what an encoder writes for this presentation alone.
        bstr p1 = programme("\x01", 1, &items[n], 1);
        bstr expected = header(p1);
        bstr one = opy_select_presentation(NULL, h, n);
        assert_true(bstr_equals(one, expected));
        talloc_free(one.start);
        talloc_free(expected.start);
        talloc_free(p1.start);
    }

    // Cut anywhere, except where the block to be skipped begins.
    size_t skipped = h.len - strlen("to be skipped") - 4;
    for (size_t n = 0; n < h.len; n++)
        assert_int_equal(count((bstr){h.start, n}), n == skipped ? 3 : 0);

    // Any bit wrong, also in the block to be skipped.
    for (size_t n = 0; n < h.len * 8; n++) {
        h.start[n / 8] ^= 1 << (n % 8);
        assert_int_equal(count(h), 0);
        h.start[n / 8] ^= 1 << (n % 8);
    }

    // Any byte of PROGRAMME replaced, under a right check.
    for (size_t n = 0; n < p.len; n++) {
        unsigned char old = p.start[n];
        for (int v = 0; v < 256; v++) {
            p.start[n] = v;
            bstr changed = header(p);
            count(changed);
            talloc_free(changed.start);
        }
        p.start[n] = old;
    }

    talloc_free(h.start);
    talloc_free(p.start);
}

static void test_lists(void)
{
    assert_int_equal(count_payload(LIST("\x02", ITEM(FR), ITEM(EN))), 2);
    assert_int_equal(count_payload(LIST("\x01", ITEM(FR))), 1);
    // A count, or a length, may be written with leading zero groups.
    assert_int_equal(count_payload(LIST("\x82\x00", ITEM(FR), ITEM(EN))), 2);
    // A level, and fields that a later version adds after it.
    assert_int_equal(count_payload(LIST("\x02", ITEM(FR "\x00"), ITEM(EN "\x03"))), 2);
    assert_int_equal(count_payload(LIST("\x01", ITEM(FR "\x83\x00"))), 1);
    assert_int_equal(count_payload(LIST("\x01", ITEM(FR "\x03" "new"))), 1);
    // A level that nobody knows, one cut, one longer than nine bytes: the stream is to
    // be refused, whichever presentation is chosen.
    assert_int_equal(count_payload(LIST("\x02", ITEM(FR), ITEM(EN "\x04"))), 0);
    assert_int_equal(count_payload(LIST("\x02", ITEM(FR "\x04"), ITEM(EN))), 0);
    assert_int_equal(count_payload(LIST("\x02", ITEM(FR), ITEM(EN "\x80"))), 0);
    assert_int_equal(count_payload(LIST("\x02", ITEM(FR), ITEM(EN
        "\x80\x80\x80\x80\x80\x80\x80\x80\x80\x00"))), 0);
    // None. What follows is read as the sources, which do not matter here.
    assert_int_equal(count_payload(LIST("\x00", ITEM(FR))), 0);
    // More than there are.
    assert_int_equal(count_payload(LIST("\x7f", ITEM(FR), ITEM(EN))), 0);
    assert_int_equal(count_payload(LIST("\xff\xff\xff\xff\xff\xff\xff\xff\x7f",
                                        ITEM(FR), ITEM(EN))), 0);
    // A number longer than nine bytes.
    assert_int_equal(count_payload(LIST("\x82\x80\x80\x80\x80\x80\x80\x80\x80\x00",
                                        ITEM(FR), ITEM(EN))), 0);
    // An element that does not exist, one given twice, a name that is not UTF-8, a
    // length that goes too far: the stream is not valid, whichever is chosen.
    assert_int_equal(count_payload(LIST("\x02", ITEM(FR), ITEM("\x00\x00\x01\x03\x00"))), 0);
    assert_int_equal(count_payload(LIST("\x02", ITEM(FR), ITEM("\x00\x00\x02\x01\x01\x00"))), 0);
    assert_int_equal(count_payload(LIST("\x02", ITEM(FR), ITEM("\x01\xe9\x00\x00\x00"))), 0);
    assert_int_equal(count_payload(LIST("\x02", ITEM(FR), ITEM("\x09" "En"))), 0);

    bstr many[OPY_MAX_PRESENTATIONS + 1];
    for (int n = 0; n < MP_ARRAY_SIZE(many); n++)
        many[n] = ITEM(EN);
    assert_int_equal(count_payload(programme("\xff\x01", 2, many, 255)), 255);
    assert_int_equal(count_payload(programme("\x80\x02", 2, many, 256)), 0);
}

static void test_blocks(void)
{
    bstr p = LIST("\x02", ITEM(FR), ITEM(EN));
    bstr head_payload = {(void *)head, sizeof(head) - 1};

    // No PROGRAMME; then one, and one more block of each type. Those that belong
    // in a unit and the odd ones that nobody knows are not valid here.
    for (int n = 0; n < 16; n++) {
        bstr h = {0};
        ADD(&h, "OPY1");
        add_block(&h, 1, head_payload);
        if (n > 0)
            add_block(&h, 2, p);
        if (n > 1)
            add_block(&h, n, p);
        bool valid = n == 1 || n == 8 || n == 10 || n == 12 || n == 14;
        assert_int_equal(count(h), valid ? 2 : 0);
        talloc_free(h.start);
    }

    // Something else first, with a right check. HEAD twice.
    for (int n = 0; n < 3; n++) {
        bstr h = {0};
        ADD(&h, "OPY1");
        add_block(&h, n == 1 ? 20 : 1, head_payload);
        if (n == 2)
            add_block(&h, 1, head_payload);
        add_block(&h, 2, p);
        assert_int_equal(count(h), n == 0 ? 2 : 0);
        talloc_free(h.start);
    }

    // Another version.
    bstr other = bstrdup(NULL, head_payload);
    other.start[0] = 0;
    bstr h = {0};
    ADD(&h, "OPY1");
    add_block(&h, 1, other);
    add_block(&h, 2, p);
    assert_int_equal(count(h), 0);
    talloc_free(other.start);
    talloc_free(h.start);

    assert_int_equal(count((bstr){0}), 0);
    talloc_free(p.start);
}

// The number of presentations found when there are so many elements, and the one
// presentation plays the last of them.
static int count_elements(int num)
{
    bstr h = {0}, head2 = {0}, p = {0}, item = {0};
    char last[] = {(num - 1) & 0x7f, 0};
    size_t last_len = 1;
    if (num > 128) {
        last[0] |= 0x80;
        last[1] = (num - 1) >> 7;
        last_len = 2;
    }

    add(&head2, head, 15);      // all that comes before the number of elements
    add(&head2, (char[]){num | 0x80, num >> 7}, 2);
    ADD(&p, "\x00" "\x00" "\x00\x00" "\x00");
    for (int n = 0; n < num; n++)
        ADD(&p, "\x00");
    ADD(&p, "\x00" "\x01");
    ADD(&item, "\x00" "\x00" "\x01");
    add(&item, last, last_len);
    ADD(&item, "\x00");
    add_sized(&p, num ? item : ITEM("\x00\x00\x00\x00"));

    ADD(&h, "OPY1");
    add_block(&h, 1, head2);
    add_block(&h, 2, p);
    int res = count(h);
    talloc_free(h.start);
    talloc_free(head2.start);
    talloc_free(p.start);
    talloc_free(item.start);
    return res;
}

static void test_elements(void)
{
    assert_int_equal(count_elements(0), 0);
    assert_int_equal(count_elements(1), 1);
    assert_int_equal(count_elements(255), 1);
    assert_int_equal(count_elements(256), 0);
}

int main(void)
{
    test_format();
    test_choice();
    test_lists();
    test_blocks();
    test_elements();
    return 0;
}
