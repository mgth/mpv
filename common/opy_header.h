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

#ifndef MP_OPY_HEADER_H
#define MP_OPY_HEADER_H

#include <stdbool.h>

#include "misc/bstr.h"

// The header of an OPY stream: what its Matroska track has as
// CodecPrivate, that is "OPY1", then the HEAD and PROGRAMME blocks, then others.
// It comes from a file and may hold anything: nothing in it is trusted.

// More presentations than this are not told apart.
#define OPY_MAX_PRESENTATIONS 255

// One way to play the stream: a language as a rule.
struct opy_presentation {
    // Point into the header. Valid UTF-8, maybe empty.
    bstr name;
    bstr language;      // BCP 47 if the encoder did well, empty if not stated
};

struct opy_format {
    int sample_rate;    // Hz
    int unit_size;      // samples of a unit: exceptions are shorter, none longer
};

// Return false if the HEAD block is damaged or not understood, or states values that
// a stream can not have.
bool opy_get_format(bstr header, struct opy_format *format);

// Set *list to the presentations of the stream, in its order: the first one is
// the default one. Return how many there are. If there is none, too many of them,
// or if the header is damaged or not understood, return 0 and set *list to NULL.
// This verifies the blocks, their checks and the presentations. A decoder has more
// to verify: the values in HEAD and in the rest of PROGRAMME.
int opy_get_presentations(void *talloc_ctx, bstr header,
                          struct opy_presentation **list);

// Return a copy of the header that lists the presentation with this index only,
// so that a decoder has nothing else to play. The rest stays as it is, down to the
// checks, except that of the PROGRAMME block. Return an empty bstr in the cases where
// opy_get_presentations() finds nothing, or if there is no such presentation.
bstr opy_select_presentation(void *talloc_ctx, bstr header, int index);

#endif
