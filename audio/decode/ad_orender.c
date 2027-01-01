/*
 * ad_orender.c — mpv audio decoder that renders spatial audio through liborender.
 *
 * Companion to ad_lavc/ad_spdif: when the user opts in with `--ad=orender` on a
 * supported stream, decode + VBAP-render the spatial objects to N-channel float
 * PCM via liborender (orender_*), instead of letting FFmpeg downmix.
 *
 * Unlike the earlier design, ad_orender does NOT hand the track back to the
 * decoder wrapper in host mode. It stays selected for the whole track and owns
 * the orender engine the whole time, so the engine's OSC listener — and thus the
 * Studio connection — stays alive whichever path the audio takes. Object
 * content stays on the spatial path; channel-based content is routed on the
 * engine's channel render mode:
 *
 *   - spatial : decode + VBAP-render through the engine (objects, or the virtual
 *               bed for plain channel content);
 *   - host    : delegate to a native child decoder (ad_lavc → PCM, or ad_spdif →
 *               bitstream passthrough; chosen by --ad-orender-host-decoder) and
 *               forward its frames untouched.
 *
 * That mode is an embedding-host override, not a Studio control: it starts as
 * spatial and --ad-orender-channel-mode=host selects host. It is read on every
 * packet, so a change through orender_set_channel_mode applies live, in both
 * directions, with no mpv restart — the engine never leaves, never yields the
 * OSC port to the standby renderer. The bridges and speaker layout come from
 * the shared omniphony config YAML (render.bridge_paths, or a single
 * render.bridge_path), resolved by liborender when the config path is NULL;
 * with neither, liborender loads every decoder bridge of the first folder that
 * holds one.
 */

#include <inttypes.h>
#include <math.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include <libavcodec/avcodec.h>

#include "mpv_talloc.h"
#include "audio/aframe.h"
#include "audio/chmap.h"
#include "audio/format.h"
#include "common/codecs.h"
#include "common/common.h"
#include "common/msg.h"
#include "demux/packet.h"
#include "demux/stheader.h"
#include "filters/f_decoder_wrapper.h"
#include "filters/filter_internal.h"
#include "options/m_config.h"
#include "osdep/timer.h"

#include "audio/decode/ad_orender.h"
#include "common/orender_abi.h"
#include "common/orender_dl.h"
#include "common/opy_header.h"

/* The option struct lives in ad_orender.h (shared with the liborender runtime
 * loader, which needs the library path before any decoder exists). */
#define OPT_BASE_STRUCT struct ad_orender_params

const struct m_sub_options ad_orender_conf = {
    .opts = (const m_option_t[]) {
        /* Explicit liborender path, overriding the loader's search order
         * (studio install → next to mpv → system). If set and unusable, the
         * loader fails hard instead of falling back — see common/orender_dl.c. */
        {"library", OPT_STRING(library_path), .flags = M_OPT_FILE},
        {"config", OPT_STRING(config_path), .flags = M_OPT_FILE},
        /* One decoder bridge, or several as a path list in the platform's
         * syntax (':' on Unix, ';' on Windows), in load order. liborender
         * splits it; empty → render.bridge_paths, then auto-discovery. */
        {"bridge-path", OPT_STRING(bridge_path), .flags = M_OPT_FILE},
        {"osc", OPT_BOOL(osc)},
        {"osc-port", OPT_INT(osc_port), M_RANGE(0, 65535)},
        {"osc-rx-port", OPT_INT(osc_rx_port), M_RANGE(0, 65535)},
        {"osc-bind", OPT_STRING(osc_bind)},
        {"osc-monitor-target", OPT_STRING(osc_monitor_target)},
        /* Initial render mode for channel-based (non-object) content. "auto" =
         * keep the engine's own starting mode, which is spatial (the legacy
         * render.channel_render_mode config key is ignored). "host" decodes
         * natively (see host-decoder); "spatial" renders through orender's
         * virtual bed. "direct"/"virtual" are legacy aliases of "spatial".
         * Studio has no control for this mode. */
        {"channel-mode", OPT_CHOICE(channel_mode_idx,
            {"auto", 0}, {"host", 1}, {"spatial", 2}, {"direct", 2}, {"virtual", 2})},
        /* Which native decoder to use in host mode: "lavc" decodes to PCM (mpv's
         * audio chain applies — the default), "spdif" passes the compressed
         * bitstream through to an AV receiver. */
        {"host-decoder", OPT_CHOICE(host_decoder_idx, {"lavc", 0}, {"spdif", 1})},
        {0}
    },
    .size = sizeof(struct ad_orender_params),
    .defaults = &(const struct ad_orender_params){
        .osc = false,
        .osc_port = 0,
        .osc_rx_port = 0,
    },
};

/* An empty option string means "unset" → pass NULL to the FFI. */
static const char *nz(const char *s) { return (s && s[0]) ? s : NULL; }

enum { HOST_DEC_LAVC = 0, HOST_DEC_SPDIF = 1 };
enum { PATH_NONE = -1, PATH_HOST = 0, PATH_SPATIAL = 1 };

/* Output scratch: frames per packet it starts sized for, and how many times a
 * short one is grown and the packet retried before it is dropped. */
enum { SCRATCH_FRAMES = 4096, SCRATCH_RETRIES = 4 };

/* The same number of retries for OPY, whose units may hold
 * 960000 samples, and two of them may come at once. */
enum { SCRATCH_RETRIES_LONG = 9 };

/* Samples handed on at once out of a long unit. */
enum { SLICE_FRAMES = 4096 };

/* What a packet without any bytes points to. */
static const uint8_t no_data[1];

/* The least a timestamp may be off without meaning a gap: several roundings to
 * 1 ms in a row (the Matroska binding of OPY). */
#define LONG_UNIT_TOLERANCE 0.002
/* How far from the timestamps the end of a unit, counted in samples, may get. */
#define LONG_UNIT_DRIFT 0.020

/* The least time between two reports of packets the engine failed on. */
#define ENGINE_ERROR_INTERVAL_NS MP_TIME_S_TO_NS(1)

/* How many packets a probe keeps for the native decoder before it gives up on a
 * decoded frame to tell the source from: over 3 s of the codec with the
 * shortest packets (1/1200 s), far more than an engine needs to give one. */
#define MAX_PROBE_PACKETS 4096

/* Where the listener is, in demuxer-timestamp microseconds (INT64_MIN: not
 * playing). Written by the player as it feeds the AO, read by the decoder,
 * which may run on another thread. Process-wide: there is one AO. */
static atomic_int_least64_t playing_pts_us = INT64_MIN;

void ad_orender_set_playing_pts(double pts)
{
    atomic_store_explicit(&playing_pts_us,
                          pts == MP_NOPTS_VALUE ? INT64_MIN : llrint(pts * 1e6),
                          memory_order_relaxed);
}

/* How a demuxer timestamp maps onto the engine's timeline (*out_pts_us):
 * from `pts_us` on, engine position = pts + `offset_us`. The two advance
 * together, so an entry is added only when the offset moves (a seek, a
 * discontinuity, timestamp drift past HEARD_SLACK_US), and a few cover
 * everything between the decoder and the speakers. */
enum { HEARD_MAP_LEN = 16, HEARD_SLACK_US = 2000 };
struct heard_entry {
    int64_t pts_us;
    int64_t offset_us;
};

struct priv {
    struct mp_log *log;
    struct mp_codec_params *codec;
    /* liborender function table (never NULL: all-stubs when the runtime load
     * failed, so every call site below stays unconditional). */
    const struct orender_dl *dl;
    OrenderRenderer *renderer;
    int sample_rate;
    int channels;
    struct mp_chmap chmap;
    uint32_t layout_channels;   // channels of the renderer's layout, as last asked (may exceed MP_NUM_CHANNELS)
    bool checked_spatial;       // built the output chmap for the spatial path
    int last_mapping;           // last orender_channel_mapping() the chmap was built for (live switch)
    /* Widest output layout this stream has produced. The scratch is sized from
     * this rather than from the mode we are nominally in: an output-mode switch
     * can land inside orender_process(), which then decodes into the NEW mode,
     * and a buffer sized for binaural stereo is then too small for a speaker
     * frame. That returned "buffer too small" and we dropped the packet —
     * audible as a plop on the switch. */
    int scratch_ch_hwm;
    /* Frames per packet the scratch holds (0 = SCRATCH_FRAMES). Doubled when a
     * packet still does not fit at the widest layout, and kept, so a stream
     * with longer packets costs one retry once, not one per packet. */
    int scratch_frames;
    float *scratch;
    struct mp_aframe_pool *pool;    // for the frames handed on
    /* The engine follows the user's decode_thread option (ABI minor >= 11):
     * a packet's audio may come back a few calls after the packet, stamped
     * with its own timestamp, and what the engine still holds at end of
     * stream is drained before the EOF goes on. */
    bool decode_thread_live;
    /* The engine may hold half a second of packets back while an option of
     * the user's needs it (ABI minor >= 13): same consequences. */
    bool look_ahead_live;
    bool draining;              // EOF seen: draining the engine before passing it on
    struct mp_frame eof_frame;  // the EOF held back while draining
    bool end_told;              // the last thing the engine was given is an empty
                                // packet at the end, and it has given nothing since
    bool source_spatial;        // container/bridge identified object content
    bool source_classified;     // first decoded presentation has been inspected
    bool force_host;            // engine unusable (no layout / create failed): always native
    bool gave_up;               // the same without a native decoder: the EOF is out
    /* IAMF and OPY: the engine's bridge needs the start of the
     * stream (the IA sequence's descriptor OBUs; the header and the programme)
     * before any unit, and the containers carry it out of band (CodecPrivate /
     * iacb), so it is fed in ahead of the first packet and again after every
     * engine reset. Neither has a native decoder in mpv: they never go to
     * host mode. */
    bool engine_only;
    const uint8_t *header;
    size_t header_len;
    bool header_pending;
    /* OPY: a packet is a unit, which states its own number of
     * samples and lasts a second as a rule. The bridge gives it in pieces, each
     * rendered when it is asked for, so that a live change of the renderer is
     * heard after a piece and not after a unit. A bridge that knows nothing of
     * this gives the whole unit as one piece.
     *
     * The time of a unit is where the one before it ends, unless the container's
     * timestamp is further from that than its rounding explains: a gap, played as
     * silence, or an overlap, where the new unit prevails. */
    bool long_units;
    double pts_tolerance;       // seconds
    double pts_drift;           // seconds
    double units_end;           // where the last unit ends (MP_NOPTS_VALUE: none yet)
    double block_end;           // the same, from its own timestamp in the container
    bool unit_open;             // the engine may have more of the current unit
    double unit_block;          // its timestamp in the container
    double unit_pts;            // where it plays
    int64_t unit_frames;        // samples of it received
    bool unit_cut;              // the next one has started: what comes is dropped
    bool next_known;            // next_block is that of the packet after it
    double next_block;          // MP_NOPTS_VALUE: none, or no timestamp
    struct mp_aframe *held;     // the piece being handed on
    bool held_waits;            // until it is known whether the unit goes on
    bool held_ends;             // held_end is known
    int held_end;               // samples of it to hand on
    int held_pos;               // samples of it already handed on
    int64_t silence;            // samples of silence to play before it
    int host_decoder_idx;       // HOST_DEC_LAVC (PCM) or HOST_DEC_SPDIF (passthrough)
    struct mp_decoder *native;  // lazily-created native child decoder for host mode
    int active_path;            // PATH_* of the last packet, for clean transitions
    struct mp_frame *probe_packets; // packets retained while classifying the source
    int num_probe_packets;
    int probe_packet_pos;
    /* Track-info codec profile (shift+I) for the spatial path. Two concerns:
     *
     *  - Lifetime: the core thread reads codec_profile from the track list
     *    (player/misc.c) and the codec-profile property, and p->codec (the
     *    demuxer-owned sh_stream codec params) outlives this decoder filter. So
     *    the storage must NOT live in our priv, which is freed when the track's
     *    decoder is torn down on a switch — a pointer into it would dangle into
     *    freed talloc that the next decode reuses as float PCM scratch (garbage
     *    in shift+I, and a c0000005 in ucrtbase's %s walk when the reused bytes
     *    carry no NUL before a page edge). profile_buf is therefore a talloc
     *    child of p->codec (allocated lazily in refresh_codec_profile), giving
     *    the published pointer demuxer lifetime: it can never dangle, even if a
     *    reader races the decoder teardown. mpv's own decoders rely on the same
     *    contract — they point codec_profile at static libavcodec literals
     *    (av_common.c) that outlive every decoder.
     *  - Concurrency: double-buffered so the reader never sees a half-written
     *    string — we fill the inactive slot, then atomically publish its pointer.
     *
     * Rebuilt only when the composed value changes (its inputs are stable per
     * presentation segment), so the hot path does no work. The cache (last_*)
     * starts at impossible sentinels so the first frame always publishes; it is
     * reset on a host->spatial switch because host-mode's child ad_lavc
     * overwrites codec_profile with its own string. */
    const char *orender_desc;   // official-cased codec name (codec_desc literal)
    char (*profile_buf)[128];   // [2][128] double-buffer; talloc child of p->codec
    int profile_slot;
    int last_objs;
    int last_dnorm;
    unsigned last_bed_sig;      // fingerprint of the bed labels (change detection)
    uint64_t last_latency;      // last engine DSP latency, for change logging
    /* The engine takes where the listener is (ABI 0.12 `heard_us`) and tells
     * Studio, which then shows each block when it is heard. */
    bool heard_supported;
    struct heard_entry heard_map[HEARD_MAP_LEN]; // ring, newest at head - 1
    int heard_map_head;
    int heard_map_len;
    int64_t heard_last_playing_us;  // the playing pts last reported
    /* Packets the engine failed on, and so dropped, since the last report;
     * the last failure's code; and when the next report is due (see
     * report_engine_errors). */
    unsigned engine_errors;
    int engine_error_code;
    int64_t engine_error_report_ns;
    struct mp_decoder public;
};

/* Map a liborender label (OrenderChannelLabel from the vendored ABI header) to
 * an mpv speaker id. The 7.1.4 default maps exactly. mpv's chmap has no
 * top-side L/R, so those degrade to NA (Phase 5: custom order). */
static int label_to_mp_speaker(uint8_t lbl)
{
    switch (lbl) {
    case OrenderChannelLabel_L:    return MP_SPEAKER_ID_FL;
    case OrenderChannelLabel_R:    return MP_SPEAKER_ID_FR;
    case OrenderChannelLabel_C:    return MP_SPEAKER_ID_FC;
    case OrenderChannelLabel_Lfe:  return MP_SPEAKER_ID_LFE;
    case OrenderChannelLabel_Ls:   return MP_SPEAKER_ID_SL;
    case OrenderChannelLabel_Rs:   return MP_SPEAKER_ID_SR;
    case OrenderChannelLabel_Lb:   return MP_SPEAKER_ID_BL;
    case OrenderChannelLabel_Rb:   return MP_SPEAKER_ID_BR;
    case OrenderChannelLabel_Cb:   return MP_SPEAKER_ID_BC;
    case OrenderChannelLabel_Lsc:  return MP_SPEAKER_ID_FLC;
    case OrenderChannelLabel_Rsc:  return MP_SPEAKER_ID_FRC;
    case OrenderChannelLabel_Lw:   return MP_SPEAKER_ID_WL;
    case OrenderChannelLabel_Rw:   return MP_SPEAKER_ID_WR;
    case OrenderChannelLabel_Lfe2: return MP_SPEAKER_ID_LFE2;
    case OrenderChannelLabel_Tfl:  return MP_SPEAKER_ID_TFL;
    case OrenderChannelLabel_Tfr:  return MP_SPEAKER_ID_TFR;
    case OrenderChannelLabel_Tfc:  return MP_SPEAKER_ID_TFC;
    case OrenderChannelLabel_Tbl:  return MP_SPEAKER_ID_TBL;
    case OrenderChannelLabel_Tbr:  return MP_SPEAKER_ID_TBR;
    case OrenderChannelLabel_Tc:   return MP_SPEAKER_ID_TC;
    /* The height tier (Lh/Rh/Ch/Lhs/Rhs, 30° over the floor speakers) has no
     * mpv speaker id either: like Tsl/Tsr/Lsd/Rsd it degrades to NA. */
    default:      return MP_SPEAKER_ID_NA;
    }
}

/* Short display name for a liborender channel label, for the bed composition in
 * the track-info profile (e.g. "LFE+11 objects"). */
static const char *label_to_short_name(uint8_t lbl)
{
    switch (lbl) {
    case OrenderChannelLabel_L:    return "L";
    case OrenderChannelLabel_R:    return "R";
    case OrenderChannelLabel_C:    return "C";
    case OrenderChannelLabel_Lfe:  return "LFE";
    case OrenderChannelLabel_Ls:   return "Ls";
    case OrenderChannelLabel_Rs:   return "Rs";
    case OrenderChannelLabel_Tfl:  return "Tfl";
    case OrenderChannelLabel_Tfr:  return "Tfr";
    case OrenderChannelLabel_Tsl:  return "Tsl";
    case OrenderChannelLabel_Tsr:  return "Tsr";
    case OrenderChannelLabel_Tbl:  return "Tbl";
    case OrenderChannelLabel_Tbr:  return "Tbr";
    case OrenderChannelLabel_Lsc:  return "Lsc";
    case OrenderChannelLabel_Rsc:  return "Rsc";
    case OrenderChannelLabel_Lb:   return "Lb";
    case OrenderChannelLabel_Rb:   return "Rb";
    case OrenderChannelLabel_Cb:   return "Cb";
    case OrenderChannelLabel_Tc:   return "Tc";
    case OrenderChannelLabel_Lsd:  return "Lsd";
    case OrenderChannelLabel_Rsd:  return "Rsd";
    case OrenderChannelLabel_Lw:   return "Lw";
    case OrenderChannelLabel_Rw:   return "Rw";
    case OrenderChannelLabel_Tfc:  return "Tfc";
    case OrenderChannelLabel_Lfe2: return "LFE2";
    case OrenderChannelLabel_Lh:   return "Lh";
    case OrenderChannelLabel_Rh:   return "Rh";
    case OrenderChannelLabel_Ch:   return "Ch";
    case OrenderChannelLabel_Lhs:  return "Lhs";
    case OrenderChannelLabel_Rhs:  return "Rhs";
    default:      return "?";
    }
}

/* Human profile string for a codec, with/without object (Atmos/DTS:X) content —
 * mirrors what ffmpeg reports on the native path so shift+I reads the same.
 * `has_objects` reflects the actually-decoded object presence (object_count > 0),
 * not the bridge's pre-decode "may be spatial" flag — a plain multichannel
 * TrueHD/E-AC3 stream carries no objects and must not be labelled Atmos.
 * The fallback for engines predating orender_source_label (ABI minor < 9):
 * it cannot tell a fixed-height DTS:X or an Auro-3D layer from plain DTS,
 * which is exactly what the engine's own label adds. */
static const char *profile_base(const char *codec, bool has_objects)
{
    if (strcmp(codec, "iamf") == 0)
        return "IAMF";
    if (strcmp(codec, "opy") == 0)
        return "OPY";
    if (strcmp(codec, "truehd") == 0)
        return has_objects ? "Dolby TrueHD + Dolby Atmos" : "Dolby TrueHD";
    if (strcmp(codec, "eac3") == 0)
        return has_objects ? "Dolby Digital Plus + Dolby Atmos" : "Dolby Digital Plus";
    if (strcmp(codec, "ac3") == 0)
        return "Dolby Digital";
    if (strcmp(codec, "dts") == 0)
        return has_objects ? "DTS:X" : "DTS";
    return codec;
}

/* FFmpeg can expose DTS:X directly in AVCodecParameters.profile, letting the
 * demuxer identify it before either decoder consumes a packet. Use that early
 * hint when available; otherwise the retained-packet probe below lets the
 * bridge classify the presentation without losing the native fallback audio. */
static bool codec_is_spatial_hint(const struct mp_codec_params *codec)
{
    const char *profile = codec->codec_profile;
    if (profile && (strstr(profile, "DTS:X") || strstr(profile, "Atmos")))
        return true;

    int av_profile = codec->lav_codecpar ? codec->lav_codecpar->profile
                                         : AV_PROFILE_UNKNOWN;
    if (strcmp(codec->codec, "dts") == 0)
        return av_profile == AV_PROFILE_DTS_HD_MA_X ||
               av_profile == AV_PROFILE_DTS_HD_MA_X_IMAX;
    if (strcmp(codec->codec, "eac3") == 0)
        return av_profile == AV_PROFILE_EAC3_DDP_ATMOS;
    if (strcmp(codec->codec, "truehd") == 0)
        return av_profile == AV_PROFILE_TRUEHD_ATMOS;
    return false;
}

/* Recompose codec_profile from the engine's live presentation info (Atmos flag,
 * bed composition, object count, DialNorm) and publish it for the track-info
 * display. Cheap and idempotent: returns immediately unless the value changed. */
static void refresh_codec_profile(struct priv *p)
{
    if (!p->renderer)
        return;

    int objs    = p->dl->object_count(p->renderer);  // >=0 / -1
    int dnorm   = p->dl->dialnorm_db(p->renderer);   // <=0 / INT32_MIN (unknown)

    /* The engine's own name for what it decodes — "DTS-HD MA + DTS:X 7.1.4",
     * "DTS-HD MA + Auro-3D 11.1", "Dolby TrueHD + Dolby Atmos" (ABI minor
     * >= 9; older engines report 0 and leave the buffer alone). A name too
     * long for the buffer is not written either, so it reads as none. */
    char label[96];
    label[0] = '\0';
    p->dl->source_label(p->renderer, label, sizeof(label));

    uint8_t bed[MP_NUM_CHANNELS];
    uint32_t bedn = p->dl->bed_layout(p->renderer, bed, MP_NUM_CHANNELS);
    /* FNV-1a fingerprint of the bed labels and the engine's label, so a bed
     * or label change (same object count) still triggers a rebuild. */
    unsigned bed_sig = 2166136261u;
    for (uint32_t i = 0; i < bedn; i++)
        bed_sig = (bed_sig ^ bed[i]) * 16777619u;
    for (const char *c = label; *c; c++)
        bed_sig = (bed_sig ^ (uint8_t)*c) * 16777619u;

    if (objs == p->last_objs && dnorm == p->last_dnorm &&
        bed_sig == p->last_bed_sig)
        return;

    /* Anchor the double-buffer to p->codec (demuxer lifetime), not our priv: the
     * core thread reads codec_profile long after a track switch has freed this
     * decoder (see the profile_buf note in struct priv). Allocated once, lazily,
     * on the first publish. talloc_zero_size aborts on OOM, so it is never NULL. */
    if (!p->profile_buf)
        p->profile_buf = talloc_zero_size(p->codec, 2 * sizeof(*p->profile_buf));

    int slot = p->profile_slot ^ 1;
    char *buf = p->profile_buf[slot];
    size_t cap = sizeof(p->profile_buf[slot]);

    int n = snprintf(buf, cap, "%s",
                     label[0] ? label : profile_base(p->codec->codec, objs > 0));
    /* "· <bed labels>+<N> objects", e.g. "· LFE+11 objects" (no bed → "· N
     * objects"). Only when there are objects (plain multichannel reports 0). */
    if (objs > 0 && n > 0 && (size_t)n < cap) {
        n += snprintf(buf + n, cap - n, " · ");
        for (uint32_t i = 0; i < bedn && n > 0 && (size_t)n < cap; i++)
            n += snprintf(buf + n, cap - n, "%s%s",
                          i ? " " : "", label_to_short_name(bed[i]));
        if (n > 0 && (size_t)n < cap)
            n += snprintf(buf + n, cap - n, "%s%d objects", bedn ? "+" : "", objs);
    }
    if (dnorm != INT32_MIN && n > 0 && (size_t)n < cap)
        snprintf(buf + n, cap - n, " · DialNorm %d dB", dnorm);

    p->codec->codec_profile = buf;   // atomic publish of the new slot
    p->profile_slot = slot;
    p->last_objs = objs;
    p->last_dnorm = dnorm;
    p->last_bed_sig = bed_sig;
}

/* Build p->chmap from the renderer's output layout. Returns false if any
 * speaker had no mpv mapping (caller still proceeds; positions are NA), and
 * leaves the chmap empty when there is no layout or it is wider than an mpv
 * channel map: p->layout_channels tells which (see no_output_chmap()). */
static bool build_chmap(struct priv *p)
{
    uint8_t labels[MP_NUM_CHANNELS];
    uint32_t n = p->dl->channel_layout(p->renderer, labels, MP_NUM_CHANNELS);
    p->layout_channels = n;
    if (n == 0 || n > MP_NUM_CHANNELS) {
        p->chmap = (struct mp_chmap){0};
        return false;
    }
    /* By-index mapping (the renderer default): a positionless chmap so mpv and
     * the AO pass channels straight through by index — output port N carries
     * layout speaker N, matching a custom rig wired in layout order. Only
     * by-name (1) builds a positional map so a position-aware sink routes by
     * speaker; <0 (error) also falls back to positionless. */
    if (p->dl->channel_mapping(p->renderer) != 1) {
        mp_chmap_set_unknown(&p->chmap, n);
        return true;
    }
    p->chmap = (struct mp_chmap){0};
    p->chmap.num = n;
    bool ok = true;
    for (uint32_t i = 0; i < n; i++) {
        int sp = label_to_mp_speaker(labels[i]);
        if (sp == MP_SPEAKER_ID_NA)
            ok = false;
        p->chmap.speaker[i] = sp;
    }
    return ok;
}

/* The renderer's output cannot be handed to mpv: build_chmap() left the chmap
 * empty. Spatial rendering is impossible, so route to the native host decoder
 * for the rest of the track rather than dropping every frame (which would
 * freeze audio), and say why.
 *
 * Either the renderer reported no output channels (e.g. the speaker layout
 * could not be resolved), or its layout has more channels than mpv carries:
 * an mp_chmap holds MP_NUM_CHANNELS of them, and every audio output and
 * conversion downstream is built on that. The engine itself renders wider
 * layouts; they are played by the standalone orender renderer, which writes
 * to its own audio output. */
static void no_output_chmap(struct mp_filter *da, struct priv *p)
{
    if (p->engine_only) {
        MP_ERR(da, "the speaker layout has %u channels, and mpv plays 1 to %d "
                   "(check it in your omniphony config)\n",
               p->layout_channels, MP_NUM_CHANNELS);
    } else if (p->layout_channels > MP_NUM_CHANNELS) {
        MP_ERR(da, "the speaker layout has %u channels and mpv carries at most "
                   "%d: decoding natively instead, without spatial rendering "
                   "(play a layout this wide with the standalone orender "
                   "renderer)\n", p->layout_channels, MP_NUM_CHANNELS);
    } else {
        MP_WARN(da, "renderer reported no output layout; decoding "
                    "natively instead (check the speaker layout in your "
                    "omniphony config)\n");
    }
    p->force_host = true;
}

/* No layout to play on, and no native decoder for this codec: the track ends
 * here, until a seek. Its packets are still taken, or they would fill the
 * demuxer's queue, which the other tracks need. */
static void give_up(struct mp_filter *da, struct priv *p)
{
    if (!p->gave_up) {
        if (!mp_pin_in_needs_data(da->ppins[1]))
            return;
        MP_ERR(da, "nothing else decodes '%s': the track stops here\n",
               p->codec->codec);
        p->gave_up = true;
        mp_pin_in_write(da->ppins[1], MP_EOF_FRAME);
    }
    if (mp_pin_out_request_data(da->ppins[0])) {
        struct mp_frame frame = mp_pin_out_read(da->ppins[0]);
        if (frame.type != MP_FRAME_EOF)
            mp_filter_internal_mark_progress(da);
        mp_frame_unref(&frame);
    }
}

/* Try each entry in `sel` with `fns->create`, stopping at the first success. */
static bool try_create_child(struct mp_filter *da, struct priv *p,
                             const struct mp_decoder_fns *fns,
                             struct mp_decoder_list *sel)
{
    for (int i = 0; i < sel->num_entries; i++) {
        p->native = fns->create(da, p->codec, sel->entries[i].decoder);
        if (p->native) {
            MP_VERBOSE(da, "host-mode native decoder: %s\n", sel->entries[i].decoder);
            return true;
        }
    }
    return false;
}

/* Lazily create the native child decoder for host mode, picking the right driver
 * + decoder for the codec via mpv's normal selection (so e.g. dts → "dca"). With
 * host-decoder=spdif, request bitstream passthrough for this codec; if that is
 * not available, fall back to lavc rather than leaving the track undecodable. */
static bool ensure_native_child(struct mp_filter *da, struct priv *p)
{
    if (p->native)
        return true;

    if (p->host_decoder_idx == HOST_DEC_SPDIF) {
        /* select_spdif_codec only enables passthrough for codecs listed in its
         * `pref`; pass this codec so the explicit choice takes effect. */
        struct mp_decoder_list *sel = select_spdif_codec(p->codec->codec, p->codec->codec);
        bool ok = try_create_child(da, p, &ad_spdif, sel);
        talloc_free(sel);
        if (!ok)
            MP_WARN(da, "spdif passthrough unavailable for %s; using lavc\n",
                    p->codec->codec);
    }

    if (!p->native) {
        struct mp_decoder_list *all = talloc_zero(NULL, struct mp_decoder_list);
        ad_lavc.add_decoders(all);
        struct mp_decoder_list *sel = mp_select_decoders(p->log, all, p->codec->codec, NULL);
        talloc_free(all);
        try_create_child(da, p, &ad_lavc, sel);
        talloc_free(sel);
    }

    if (!p->native) {
        MP_ERR(da, "could not create a host-mode native decoder for %s\n",
               p->codec->codec);
        return false;
    }
    return true;
}

static void clear_probe_packets(struct priv *p)
{
    for (int i = p->probe_packet_pos; i < p->num_probe_packets; i++)
        mp_frame_unref(&p->probe_packets[i]);
    p->num_probe_packets = 0;
    p->probe_packet_pos = 0;
}

/* Host mode: pump the native child — forward packets in, decoded frames out. */
static void process_host(struct mp_filter *da, struct priv *p)
{
    if (!ensure_native_child(da, p)) {
        mp_filter_internal_mark_failed(da);
        return;
    }

    struct mp_pin *child_in = p->native->f->pins[0];
    struct mp_pin *child_out = p->native->f->pins[1];

    // Drain decoded frames to our output (and forward EOF transparently).
    if (mp_pin_can_transfer_data(da->ppins[1], child_out)) {
        struct mp_frame frame = mp_pin_out_read(child_out);
        mp_pin_in_write(da->ppins[1], frame);
    }
    // Feed input packets to the child.
    if (p->probe_packet_pos < p->num_probe_packets &&
        mp_pin_in_needs_data(child_in))
    {
        struct mp_frame frame = p->probe_packets[p->probe_packet_pos];
        p->probe_packets[p->probe_packet_pos++] = MP_NO_FRAME;
        mp_pin_in_write(child_in, frame);
        if (p->probe_packet_pos == p->num_probe_packets) {
            p->num_probe_packets = 0;
            p->probe_packet_pos = 0;
        }
    } else if (mp_pin_can_transfer_data(child_in, da->ppins[0])) {
        struct mp_frame frame = mp_pin_out_read(da->ppins[0]);
        mp_pin_in_write(child_in, frame);
    }
}

/* The engine's timeline restarts (orender_reset): nothing mapped still holds. */
static void heard_map_clear(struct priv *p)
{
    p->heard_map_head = 0;
    p->heard_map_len = 0;
    p->heard_last_playing_us = INT64_MIN;
}

/* Audio stamped `pts` (before the DSP latency shift: the content the engine
 * decoded there) sits at `pos_us` on the engine's timeline. */
static void heard_map_note(struct priv *p, double pts, int64_t pos_us)
{
    if (!p->heard_supported || pts == MP_NOPTS_VALUE)
        return;
    int64_t pts_us = llrint(pts * 1e6);
    int64_t offset_us = pos_us - pts_us;
    if (p->heard_map_len > 0) {
        const struct heard_entry *last =
            &p->heard_map[(p->heard_map_head + HEARD_MAP_LEN - 1) % HEARD_MAP_LEN];
        if (llabs(offset_us - last->offset_us) <= HEARD_SLACK_US && pts_us >= last->pts_us)
            return;
    }
    p->heard_map[p->heard_map_head] = (struct heard_entry){pts_us, offset_us};
    p->heard_map_head = (p->heard_map_head + 1) % HEARD_MAP_LEN;
    if (p->heard_map_len < HEARD_MAP_LEN)
        p->heard_map_len++;
}

/* Tell the engine where the listener is on its timeline: the playing pts,
 * through the newest mapping that starts at or before it. A pts the map does
 * not reach yet (the old timeline still playing out after a seek) says
 * nothing. */
static void report_heard(struct priv *p)
{
    if (!p->heard_supported || !p->renderer)
        return;
    int64_t playing = atomic_load_explicit(&playing_pts_us, memory_order_relaxed);
    if (playing == INT64_MIN || playing == p->heard_last_playing_us)
        return;
    for (int n = 1; n <= p->heard_map_len; n++) {
        const struct heard_entry *e =
            &p->heard_map[(p->heard_map_head + HEARD_MAP_LEN - n) % HEARD_MAP_LEN];
        if (e->pts_us > playing)
            continue;
        int64_t heard = playing + e->offset_us;
        char value[24];
        snprintf(value, sizeof(value), "%" PRId64, heard > 0 ? heard : 0);
        p->dl->set_option(p->renderer, "heard_us", value);
        p->heard_last_playing_us = playing;
        return;
    }
}

/* Report the packets the engine failed on since the last report. A stretch
 * of stream it cannot decode fails packet after packet, over a thousand times
 * a second for the shortest access units, so they are counted and reported
 * together: the first at once, the rest once per ENGINE_ERROR_INTERVAL_NS
 * (`flush`: now, whatever the time, because nothing will ask again). */
static void report_engine_errors(struct mp_filter *da, struct priv *p, bool flush)
{
    int64_t now = mp_time_ns();
    if (now < p->engine_error_report_ns && !flush)
        return;
    MP_ERR(da, "orender_process error %d; dropped %u packet%s\n",
           p->engine_error_code, p->engine_errors,
           p->engine_errors == 1 ? "" : "s");
    p->engine_errors = 0;
    p->engine_error_report_ns = now + ENGINE_ERROR_INTERVAL_NS;
}

/* One call into the engine: the packet when there is one, else a drain call,
 * for what its decode thread still holds. */
static int engine_call(struct priv *p, struct demux_packet *mpkt, int64_t pts_us,
                       float *samples, size_t capacity, uintptr_t *n_frames,
                       uint32_t *n_ch, int64_t *out_pts_us)
{
    if (mpkt) {
        if (p->header_pending) {
            /* It configures the decoder and produces no audio, so whatever
             * this call reports is overwritten below. */
            int ret = p->dl->process(p->renderer, p->header,
                                     p->header_len, INT64_MIN, samples,
                                     capacity, n_frames, n_ch, out_pts_us);
            if (ret < 0)
                return ret;
            p->header_pending = false;
            if (p->long_units) {
                /* An empty packet here tells the bridge that it will be asked
                 * for the rest of a unit, with empty packets too, and that the
                 * units are put at their time here: it must not add silence for
                 * those that are missing. */
                ret = p->dl->process(p->renderer, no_data, 0, INT64_MIN, samples,
                                     capacity, n_frames, n_ch, out_pts_us);
                if (ret < 0)
                    return ret;
            }
        }
        return p->dl->process(p->renderer, mpkt->buffer, mpkt->len, pts_us,
                              samples, capacity, n_frames, n_ch, out_pts_us);
    }
    return p->dl->drain(p->renderer, samples, capacity, n_frames, n_ch,
                        out_pts_us);
}

/* OPY: the next piece of the current unit; no samples if it is
 * over. *drain: whether it comes from what the engine's decode thread holds,
 * which a retry with a larger buffer must know. */
static int engine_continue(struct priv *p, int64_t pts_us, float *samples,
                           size_t capacity, uintptr_t *n_frames, uint32_t *n_ch,
                           int64_t *out_pts_us, bool *drain)
{
    if (!*drain) {
        int ret = p->dl->process(p->renderer, no_data, 0, pts_us, samples,
                                 capacity, n_frames, n_ch, out_pts_us);
        if (ret != 0 || *n_frames > 0 || !p->decode_thread_live)
            return ret;
        /* Nothing, or nothing yet. This waits for it. */
        *drain = true;
    }
    return engine_call(p, NULL, 0, samples, capacity, n_frames, n_ch, out_pts_us);
}

/* The end of the stream: what the engine still holds, a packet's audio per call;
 * no samples once it holds nothing. For OPY, also what the bridge
 * holds back until it knows what follows, which an empty packet tells. The order
 * is that of "End of stream" in Omniphony's ABI.md: drain until nothing comes, an
 * empty packet, drain again, until neither gives anything. *empty: whether the call
 * is the empty packet, which a retry with a larger buffer must know. */
static int engine_finish(struct priv *p, float *samples, size_t capacity,
                         uintptr_t *n_frames, uint32_t *n_ch,
                         int64_t *out_pts_us, bool *empty)
{
    while (1) {
        int ret;
        if (*empty) {
            ret = p->dl->process(p->renderer, no_data, 0, INT64_MIN, samples,
                                 capacity, n_frames, n_ch, out_pts_us);
            if (ret > 0)
                return ret;
            *empty = false;
            p->end_told = true;
        } else {
            ret = p->dl->drain(p->renderer, samples, capacity, n_frames, n_ch,
                               out_pts_us);
            if (ret == 0 && *n_frames == 0) {
                if (!p->long_units || p->end_told)
                    return 0;
                *empty = true;
                continue;
            }
        }
        if (ret == 0 && *n_frames > 0)
            p->end_told = false;
        if (ret != 0 || *n_frames > 0)
            return ret;
    }
}

/* The probe is over and the source is channel-based, or never gave a frame to
 * tell from: the native decoder plays it from the first packet probed, and
 * then the EOF, when it has been read. The decoded fact, or the lack of any,
 * overrides the provisional container hint: left on, it would bounce the next
 * packet back to the spatial path, away from the packets to replay. */
static void probed_host(struct mp_filter *da, struct priv *p)
{
    if (p->eof_frame.type) {
        MP_TARRAY_APPEND(p, p->probe_packets, p->num_probe_packets, p->eof_frame);
        p->eof_frame = MP_NO_FRAME;
    }
    p->draining = false;
    p->source_spatial = false;
    p->source_classified = true;
    p->active_path = PATH_HOST;
    p->dl->overlay_set_rendering(0);
    p->dl->overlay_clear();
    process_host(da, p);
}

/* OPY: whether a unit with this timestamp in the container plays
 * right after the one before it. Its timestamp and the one of the packet before
 * are both rounded, which must not add up from one unit to the next. */
static bool follows_on(struct priv *p, double pts)
{
    /* The engine carries timestamps in whole microseconds. */
    return fabs(pts - p->block_end) <= p->pts_tolerance + 1e-6 &&
           fabs(pts - p->units_end) <= p->pts_drift + 1e-6;
}

/* OPY: the first piece of a unit is there. Find where the unit
 * plays, given its timestamp in the container. */
static void place_unit(struct mp_filter *da, struct priv *p)
{
    double pts = p->unit_block;
    p->silence = 0;
    if (pts == MP_NOPTS_VALUE)
        pts = p->unit_block = p->block_end;
    if (pts != MP_NOPTS_VALUE && p->units_end != MP_NOPTS_VALUE) {
        double gap = pts - p->units_end;
        if (follows_on(p, pts)) {
            pts = p->units_end;
        } else if (gap > 0) {
            p->silence = llrint(gap * p->sample_rate);
            MP_VERBOSE(da, "gap of %f s at %f: silence\n", gap, p->units_end);
        } else if (gap < 0) {
            MP_WARN(da, "timestamps go back from %f to %f\n", p->units_end, pts);
        }
    }
    p->unit_pts = pts;
}

/* OPY: count what is received of the current unit as its end. */
static void update_unit_end(struct priv *p)
{
    if (p->unit_pts == MP_NOPTS_VALUE || p->sample_rate <= 0)
        return;
    double length = p->unit_frames / (double)p->sample_rate;
    p->units_end = p->unit_pts + length;
    p->block_end = p->unit_block + length;
}

/* OPY: take a piece of the current unit. */
static void hold_piece(struct mp_filter *da, struct priv *p, struct mp_aframe *piece)
{
    int size = mp_aframe_get_size(piece);
    p->unit_frames += size;
    update_unit_end(p);
    if (p->held) {
        /* It waited to know whether the unit goes on. It does. */
        int before = mp_aframe_get_size(p->held);
        struct mp_aframe *both = mp_aframe_create();
        mp_aframe_config_copy(both, p->held);
        if (mp_aframe_config_equals(p->held, piece) &&
            mp_aframe_pool_allocate(p->pool, both, before + size) >= 0 &&
            mp_aframe_copy_samples(both, 0, p->held, 0, before) &&
            mp_aframe_copy_samples(both, before, piece, 0, size))
        {
            mp_aframe_set_pts(both, mp_aframe_get_pts(p->held));
            talloc_free(piece);
            piece = both;
        } else {
            MP_VERBOSE(da, "the output changed: %d samples lost\n", before);
            talloc_free(both);
        }
        talloc_free(p->held);
    }
    p->held = piece;
    p->held_pos = 0;
    p->held_waits = p->held_ends = false;
}

/* OPY: find what is to be handed on of the piece that is held:
 * all of it, or as far as where the next unit starts. Returns false if that is
 * not known yet: the next packet is not there, or held_waits is set and the
 * engine must be asked for more of the unit. */
static bool find_held_end(struct mp_filter *da, struct priv *p)
{
    if (!p->next_known) {
        /* The packet is only looked at. */
        if (!mp_pin_out_request_data(da->ppins[0]))
            return false;
        struct mp_frame frame = mp_pin_out_read(da->ppins[0]);
        p->next_block = MP_NOPTS_VALUE;
        if (frame.type == MP_FRAME_PACKET)
            p->next_block = ((struct demux_packet *)frame.data)->pts;
        mp_pin_out_unread(da->ppins[0], frame);
        p->next_known = true;
    }

    int size = mp_aframe_get_size(p->held);
    double next = p->next_block;
    if (next != MP_NOPTS_VALUE && p->unit_pts != MP_NOPTS_VALUE &&
        p->sample_rate > 0)
    {
        int64_t overlap = llrint((p->units_end - next) * p->sample_rate);
        /* If the next one starts before this one even does, by either clock,
         * there is nothing right to do: what it overlaps has been played.
         * place_unit() warns. */
        if (overlap > 0 &&
            next >= MPMIN(p->unit_pts, p->unit_block) - p->pts_tolerance) {
            /* What is still to come of this unit moves both ends that
             * follows_on() looks at. Where the next one is past the reach of the
             * first of them, that may bring it within. */
            bool short_of = p->unit_open &&
                next > p->block_end + p->pts_tolerance &&
                p->units_end - next <= p->pts_drift;
            if (!follows_on(p, next) && !short_of) {
                MP_VERBOSE(da, "overlap at %f\n", next);
                size -= MPMIN(overlap, size);
                p->units_end = next;
                p->unit_cut = true;
            } else if (p->unit_open) {
                p->held_waits = true;
                return false;
            }
        }
    }
    p->held_ends = true;
    p->held_end = size;
    return true;
}

/* Hand on the next slice of what is held: the silence before it, then it. */
static void write_held(struct mp_filter *da, struct priv *p)
{
    if (!mp_pin_in_needs_data(da->ppins[1]))
        return;
    if (!p->held_ends && !find_held_end(da, p)) {
        if (p->held_waits)
            mp_filter_internal_mark_progress(da);
        return;
    }

    int left = p->held_end - p->held_pos;
    if (p->silence <= 0 && left <= 0) {
        TA_FREEP(&p->held);
        mp_filter_internal_mark_progress(da);
        return;
    }
    if (p->silence <= 0 && p->held_pos == 0 &&
        left <= MPMAX(SLICE_FRAMES, p->sample_rate / 20))
    {
        /* As a rule: a piece goes on as it is, 40 ms long. */
        struct mp_aframe *piece = p->held;
        p->held = NULL;
        mp_aframe_set_size(piece, left);
        mp_pin_in_write(da->ppins[1], MAKE_FRAME(MP_FRAME_AUDIO, piece));
        return;
    }
    int n = p->silence > 0 ? MPMIN(p->silence, SLICE_FRAMES)
                           : MPMIN(left, SLICE_FRAMES);
    double rate = mp_aframe_get_effective_rate(p->held);
    double pts = mp_aframe_get_pts(p->held);

    struct mp_aframe *slice = mp_aframe_create();
    mp_aframe_config_copy(slice, p->held);
    bool ok = mp_aframe_pool_allocate(p->pool, slice, n) >= 0;
    if (ok) {
        ok = p->silence > 0
             ? mp_aframe_set_silence(slice, 0, n)
             : mp_aframe_copy_samples(slice, 0, p->held, p->held_pos, n);
    }
    if (!ok) {
        MP_ERR(da, "failed to make an output frame of %d samples\n", n);
        talloc_free(slice);
        TA_FREEP(&p->held);
        mp_filter_internal_mark_failed(da);
        return;
    }
    if (pts != MP_NOPTS_VALUE)
        mp_aframe_set_pts(slice, pts + (p->held_pos - (double)p->silence) / rate);

    if (p->silence > 0) {
        p->silence -= n;
    } else {
        p->held_pos += n;
    }
    if (p->silence <= 0 && p->held_pos >= p->held_end)
        TA_FREEP(&p->held);
    mp_pin_in_write(da->ppins[1], MAKE_FRAME(MP_FRAME_AUDIO, slice));
}

/* Nothing handed on so far says where the next unit plays. */
static void forget_units(struct priv *p)
{
    TA_FREEP(&p->held);
    p->silence = 0;
    p->units_end = p->block_end = MP_NOPTS_VALUE;
    p->unit_open = p->held_waits = false;
}

/* Spatial mode: decode + VBAP-render through the engine. */
static void process_spatial(struct mp_filter *da, struct priv *p, bool probe_host)
{
    struct mp_frame inframe = MP_NO_FRAME;
    struct demux_packet *mpkt = NULL;
    bool more = p->unit_open;   // ask for the next piece of a unit
    if (p->draining || more) {
        /* End of stream: hand on what the engine still holds, a packet's
         * audio per pass, then the EOF held back for it. Or in the middle of
         * a unit: the engine has its packet already. */
        if (!mp_pin_in_needs_data(da->ppins[1]))
            return;
    } else {
        if (!mp_pin_can_transfer_data(da->ppins[1], da->ppins[0]))
            return;

        inframe = mp_pin_out_read(da->ppins[0]);
        if (inframe.type == MP_FRAME_EOF) {
            if (p->engine_errors)
                report_engine_errors(da, p, true);
            if (p->decode_thread_live || p->look_ahead_live || p->long_units) {
                /* While probing too: what the engine holds may be the first
                 * audio there is to classify the source from. */
                p->draining = true;
                p->end_told = false;
                /* Nothing follows what comes now. */
                p->next_known = true;
                p->next_block = MP_NOPTS_VALUE;
                p->eof_frame = inframe;
                mp_filter_internal_mark_progress(da);
            } else if (probe_host && p->num_probe_packets > 0) {
                p->eof_frame = inframe;
                probed_host(da, p);
            } else {
                mp_pin_in_write(da->ppins[1], inframe);
            }
            return;
        } else if (inframe.type != MP_FRAME_PACKET) {
            if (inframe.type) {
                MP_ERR(da, "unknown frame type\n");
                mp_filter_internal_mark_failed(da);
            }
            return;
        }
        mpkt = inframe.data;
    }

    struct mp_aframe *out = NULL;
    bool failed = false;
    /* Demuxer timestamp; drives A/V sync (see below). With the engine's decode
     * thread on, the audio that comes back belongs to an earlier packet, so it
     * is replaced below by that packet's own timestamp. */
    double pts = mpkt ? mpkt->pts : MP_NOPTS_VALUE;

    /* The output channel count can change mid-stream (Studio toggling the
     * binaural ⇄ speaker output mode), so refresh it every packet and size
     * the scratch buffer for the current mode. */
    uint32_t cur_ch = p->dl->channel_count(p->renderer);
    if (cur_ch > 0 && cur_ch <= MP_NUM_CHANNELS && (int)cur_ch != p->channels)
        p->channels = (int)cur_ch;
    int ch = p->channels > 0 ? p->channels : 1;
    /* Never shrink back to the current mode's width — see scratch_ch_hwm. */
    if (ch > p->scratch_ch_hwm)
        p->scratch_ch_hwm = ch;
    if (p->scratch_frames <= 0)
        p->scratch_frames = SCRATCH_FRAMES;
    size_t capacity = (size_t)p->scratch_frames * (size_t)p->scratch_ch_hwm;
    MP_TARRAY_GROW(p, p->scratch, capacity - 1);
    float *samples = p->scratch;

    uintptr_t n_frames = 0;
    uint32_t n_ch = 0;
    int64_t out_pts_us = 0;
    /* INT64_MIN stands for "no timestamp" on the way through the engine. */
    int64_t pts_us = !mpkt || mpkt->pts == MP_NOPTS_VALUE
                     ? INT64_MIN : (int64_t)llrint(mpkt->pts * 1e6);

    report_heard(p);

    if (p->long_units && mpkt) {
        p->unit_open = true;
        p->unit_block = pts;
        p->unit_frames = 0;
        p->unit_cut = p->next_known = false;
    }
    if (more) {
        pts = p->unit_block;
        pts_us = pts == MP_NOPTS_VALUE ? INT64_MIN : (int64_t)llrint(pts * 1e6);
    }
    bool from_drain = false;
    bool from_empty = false;
    int ret = more ? engine_continue(p, pts_us, samples, capacity, &n_frames,
                                     &n_ch, &out_pts_us, &from_drain)
            : mpkt ? engine_call(p, mpkt, pts_us, samples, capacity,
                                 &n_frames, &n_ch, &out_pts_us)
                   : engine_finish(p, samples, capacity, &n_frames, &n_ch,
                                   &out_pts_us, &from_empty);
    /* A short buffer: the packet is decoded and rendered already, and an engine
     * from ABI 0.10 on (Omniphony #570) holds that audio and hands it back when
     * called again with the same packet, without decoding it a second time.
     * Grow the scratch and retry: to the width the renderer reports now (an
     * output-mode switch landing inside the call), else to twice the frames.
     * Both stay raised, so this costs a retry the first time, not every packet.
     * Older engines would decode the packet again and advance the bridge
     * twice, so for them the packet is dropped, as before. */
    int retries = p->long_units ? SCRATCH_RETRIES_LONG : SCRATCH_RETRIES;
    for (int attempt = 0; ret > 0 && attempt < retries; attempt++) {
        uint32_t now_ch = p->dl->channel_count(p->renderer);
        if (p->dl->abi_minor < 10) {
            if (now_ch > 0 && now_ch <= MP_NUM_CHANNELS && (int)now_ch > p->scratch_ch_hwm)
                p->scratch_ch_hwm = (int)now_ch;
            break;
        }
        if (now_ch > 0 && now_ch <= MP_NUM_CHANNELS && (int)now_ch > p->scratch_ch_hwm) {
            p->scratch_ch_hwm = (int)now_ch;
        } else {
            p->scratch_frames *= 2;
        }
        MP_VERBOSE(da, "orender output buffer too small (%zu floats); retrying "
                       "with %d frames x %d ch\n", capacity, p->scratch_frames,
                   p->scratch_ch_hwm);
        capacity = (size_t)p->scratch_frames * (size_t)p->scratch_ch_hwm;
        MP_TARRAY_GROW(p, p->scratch, capacity - 1);
        samples = p->scratch;
        ret = more ? engine_continue(p, pts_us, samples, capacity, &n_frames,
                                     &n_ch, &out_pts_us, &from_drain)
            : mpkt ? engine_call(p, mpkt, pts_us, samples, capacity,
                                 &n_frames, &n_ch, &out_pts_us)
                   : engine_finish(p, samples, capacity, &n_frames, &n_ch,
                                   &out_pts_us, &from_empty);
    }
    if (more && (ret != 0 || n_frames == 0)) {
        /* The unit is over, or the engine failed on the rest of it. */
        p->unit_open = p->held_waits = false;
    }
    if (ret < 0 && (mpkt || more)) {
        /* The engine could not decode or render the packet (the bridge
         * rejected it, say). Its audio is lost, the stream is not: drop it and
         * go on with the next one, as mpv's own decoders do. Ending the pass
         * as failed would leave nothing asking this filter to run again, and
         * playback frozen until the next seek. */
        p->engine_errors++;
        p->engine_error_code = ret;
        report_engine_errors(da, p, false);
        if (probe_host) {
            /* The packet at fault may be one before it: the native decoder is
             * to have them all. */
            MP_TARRAY_APPEND(p, p->probe_packets, p->num_probe_packets, inframe);
            mpkt = NULL;
        }
        goto done;
    }
    if (ret < 0) {
        /* A failed drain is not retried: an engine that fails every time
         * would keep this filter spinning. What it still held is given up,
         * and the EOF goes on below. */
        MP_ERR(da, "orender error %d at the end; dropping what the engine "
                   "still held\n", ret);
        n_frames = 0;
    }
    if (p->engine_errors)
        report_engine_errors(da, p, false);
    if (ret > 0) {
        MP_WARN(da, "orender output buffer too small (%zu floats, renderer "
                    "reports %u ch); dropping packet\n", capacity,
                p->dl->channel_count(p->renderer));
        goto done;
    }

    if (!mpkt && !more && n_frames == 0) {
        /* Drained: nothing is left in the engine, so the EOF can go on. */
        if (probe_host && p->num_probe_packets > 0) {
            /* Not one frame to classify from. (With no packet either, nothing
             * is known of the source: it is probed again after a seek.) */
            probed_host(da, p);
            return;
        }
        p->draining = false;
        mp_pin_in_write(da->ppins[1], p->eof_frame);
        p->eof_frame = MP_NO_FRAME;
        return;
    }

    if (p->dl->have_output_packet_pts && !p->long_units) {
        int64_t in_pts = INT64_MIN;
        if (p->dl->output_packet_pts(p->renderer, &in_pts) == 1)
            pts = in_pts == INT64_MIN ? MP_NOPTS_VALUE : in_pts / 1e6;
    }

    if (probe_host && mpkt) {
        /* Keep ownership of every packet until the bridge can classify the
         * first decoded presentation. If it is a plain channel stream, replay
         * these packets into the native decoder so probing loses no audio. */
        MP_TARRAY_APPEND(p, p->probe_packets, p->num_probe_packets, inframe);
        inframe = MP_NO_FRAME;
        mpkt = NULL;
    }

    /* Classify only from *decoded* frames: before the first frame,
     * has_objects reports the bridge's container-level guess (e.g. TrueHD
     * assumes objects until proven otherwise), and latching that guess is
     * exactly the failure the live-fact contract forbids. */
    int spatial = p->dl->has_objects(p->renderer);
    if (spatial == 1 && n_frames > 0) {
        p->source_spatial = true;
        p->source_classified = true;
        clear_probe_packets(p);
        p->dl->overlay_set_rendering(1);
    } else if (probe_host && n_frames > 0) {
        /* The bridge produced a real non-object frame: classification is now
         * definitive. Discard the probe render and replay from packet zero
         * via the native child. */
        probed_host(da, p);
        return;
    }

    if (n_frames == 0)
        goto done;   /* packet consumed; no output yet (need more data) */

    /* The copy at the end of this function is sized from the (n_frames, n_ch)
     * orender_process reports, but reads out of `samples`, which we allocated.
     * Bound it: a report exceeding what the call was allowed to fill would read
     * past the scratch and play adjacent heap as PCM. A renderer bug made
     * exactly that happen (a mode switch racing the channel count), so this
     * stays as a cheap guard on a memcpy that crosses the FFI trust boundary. */
    if ((size_t)n_frames * (size_t)n_ch > capacity) {
        MP_ERR(da, "orender reported %zu frames x %u ch from a %zu-float "
                   "buffer; dropping frame\n", (size_t)n_frames, n_ch, capacity);
        goto done;
    }

    /* Resolve the output chmap on the first *decoded* frame. Deferred until
     * n_frames > 0: the layout is only meaningful once the bridge has decoded a
     * frame (AC-3/DTS need several packets to acquire sync). */
    if (!p->checked_spatial) {
        p->checked_spatial = true;
        p->last_mapping = p->dl->channel_mapping(p->renderer);
        if (!build_chmap(p)) {
            if (p->chmap.num == 0) {
                no_output_chmap(da, p);
                goto done;
            }
            MP_WARN(da, "output layout has speakers with no mpv mapping\n");
        }
    }

    /* Live output-mode switches change the channel count mid-stream: rebuild
     * the chmap so the frame below is allocated for what we actually copy —
     * mpv's filter chain renegotiates downstream formats per frame. Without
     * this, switching binaural → speakers made the memcpy below write
     * n_frames × 12 floats into a 2-channel plane (heap corruption, SIGSEGV).
     */
    if (n_ch > 0 && n_ch != (uint32_t)p->chmap.num) {
        MP_VERBOSE(da, "renderer output changed to %u channels; renegotiating chmap\n",
                   n_ch);
        if (!build_chmap(p)) {
            if (p->chmap.num == 0) {
                /* A live switch to a layout mpv cannot carry (or to none):
                 * the same way out as on the first frame. */
                no_output_chmap(da, p);
                goto done;
            }
            MP_WARN(da, "output layout has speakers with no mpv mapping\n");
        }
        if (n_ch != (uint32_t)p->chmap.num) {
            /* Safety net: still inconsistent → drop this frame instead of
             * overflowing the plane. */
            MP_ERR(da, "channel count %u does not match output layout (%d); "
                       "dropping frame\n", n_ch, p->chmap.num);
            goto done;
        }
    }

    /* Live by-index/by-name switch: same channel count, but the chmap flips
     * between positionless (by_index) and positional (by_name). The count check
     * above misses it, so poll the mapping and rebuild on change — the new chmap
     * set on the frame below makes mpv's filter chain reconfigure the output. */
    {
        int cur_mapping = p->dl->channel_mapping(p->renderer);
        if (cur_mapping != p->last_mapping) {
            MP_VERBOSE(da, "output channel mapping changed (%d -> %d); rebuilding chmap\n",
                       p->last_mapping, cur_mapping);
            build_chmap(p);
            p->last_mapping = cur_mapping;
        }
    }

    /* Now that a real frame has decoded, the engine knows the presentation's
     * name (or Atmos flag), object count and DialNorm — surface them as the
     * track's codec profile so shift+I matches the native path (and adds
     * objects + DialNorm). */
    refresh_codec_profile(p);

    /* Compensate the engine's constant DSP latency (ABI minor >= 7; the stub
     * reports 0): with the linear-phase FIR crossover active, the samples in
     * this frame render input from `latency` samples earlier, so stamping
     * them earlier by the same amount lines the video up with what is
     * actually heard. Polled per frame — the figure changes when the
     * crossover engine or the output mode is switched live in Studio; mpv
     * absorbs the resulting PTS step as an ordinary A/V resync. */
    uint64_t latency = p->dl->output_latency_samples(p->renderer);
    if (latency != p->last_latency) {
        MP_VERBOSE(da, "render output latency: %llu samples (%.1f ms)\n",
                   (unsigned long long)latency,
                   p->sample_rate > 0 ? latency * 1000.0 / p->sample_rate : 0.0);
        p->last_latency = latency;
    }
    if (p->long_units) {
        if (p->unit_cut)
            goto done;      /* the next unit plays there */
        if (p->unit_frames == 0)
            place_unit(da, p);
        pts = p->unit_pts;
        if (pts != MP_NOPTS_VALUE && p->sample_rate > 0)
            pts += p->unit_frames / (double)p->sample_rate;
    }

    /* Mapped before the shift below: the engine marks a block where it
     * decoded it, and the listener reaches that block when the content it
     * decoded there plays, which is this pts. */
    if (n_frames > 0)
        heard_map_note(p, pts, out_pts_us);
    if (latency > 0 && p->sample_rate > 0 && pts != MP_NOPTS_VALUE)
        pts -= (double)latency / p->sample_rate;

    out = mp_aframe_create();
    mp_aframe_set_format(out, AF_FORMAT_FLOAT);   /* interleaved float32 */
    mp_aframe_set_rate(out, p->sample_rate);
    mp_aframe_set_chmap(out, &p->chmap);
    /* Timestamp from the demuxer packet PTS (like ad_spdif), NOT the engine's
     * internal sample clock (out_pts_us): that clock resets to 0 on seek
     * (orender_reset), which puts the audio in the past so mpv drops every
     * frame after a seek — video keeps playing but audio goes silent while the
     * renderer is still producing samples. The packet PTS tracks seeks. */
    mp_aframe_set_pts(out, pts);

    /* format + rate + chmap must be set before allocating the data buffer. */
    if (mp_aframe_pool_allocate(p->pool, out, n_frames) < 0) {
        MP_ERR(da, "failed to allocate output frame (%zu frames, %u ch)\n",
               n_frames, n_ch);
        TA_FREEP(&out);
        failed = true;
        goto done;
    }

    uint8_t **data = mp_aframe_get_data_rw(out);
    if (!data || !data[0]) {
        MP_ERR(da, "no writable output plane\n");
        TA_FREEP(&out);
        failed = true;
        goto done;
    }
    memcpy(data[0], samples, n_frames * (size_t)n_ch * sizeof(float));

    if (p->long_units) {
        hold_piece(da, p, out);
        out = NULL;
    }

done:
    talloc_free(mpkt);
    if (probe_host && p->num_probe_packets >= MAX_PROBE_PACKETS) {
        MP_WARN(da, "no frame from orender in %d packets; decoding natively\n",
                p->num_probe_packets);
        probed_host(da, p);
        return;
    }
    if (p->held) {
        write_held(da, p);
    } else if (out) {
        mp_pin_in_write(da->ppins[1], MAKE_FRAME(MP_FRAME_AUDIO, out));
    } else if (failed) {
        mp_filter_internal_mark_failed(da);
    } else {
        // No output frame this pass: re-run so the graph stays active. The bridge
        // needs several packets to acquire sync for some codecs (AC-3/DTS) before
        // the first decoded frame, so early packets legitimately yield zero
        // frames; re-running requests the next packet. Without this mpv never
        // gets a first frame, the audio output is never created, and playback
        // freezes on the first video frame with no sound. (Also covers the
        // re-sync after a host→spatial switch, where the bridge was just reset,
        // and a packet dropped because the engine failed on it.)
        mp_filter_internal_mark_progress(da);
    }
}

static void ad_orender_process(struct mp_filter *da)
{
    struct priv *p = da->priv;

    if (p->engine_only && p->force_host) {
        give_up(da, p);
        return;
    }

    if (p->held && !p->held_waits) {
        write_held(da, p);
        return;
    }

    /* The live channel mode only selects what to do with channel-based sources.
     * Object content identified by the container or bridge always stays on the
     * spatial path, whatever the channel render mode says. */
    int mode = p->renderer ? p->dl->channel_mode(p->renderer) : 0;
    bool probe_host = !p->force_host && !p->source_classified && mode != 1;

    /* Past the EOF, only the drain is left: it goes through the spatial path
     * whatever the live mode says, since only the engine holds that audio. */
    if (p->draining) {
        process_spatial(da, p, probe_host);
        return;
    }

    bool host = p->force_host || (!probe_host && !p->source_spatial && mode != 1);
    int path = host ? PATH_HOST : PATH_SPATIAL;

    /* On a mode flip, flush stale state on the side we switch *to* so it starts
     * clean: the engine's bridge re-acquires sync (it wasn't fed during host),
     * and the native child drops any partial state from a previous host stint. */
    if (path != p->active_path) {
        if (path == PATH_SPATIAL) {
            if (p->renderer)
                p->dl->reset(p->renderer);
            p->header_pending = p->engine_only;
            heard_map_clear(p);
            p->checked_spatial = false;
            p->dl->overlay_set_rendering(1);  // show the spatial overlay again
            /* A host stint's child ad_lavc overwrote codec_desc/codec_profile
             * with its own strings; restore our desc and force the next frame to
             * republish our profile (reset the cache to impossible sentinels). */
            p->codec->codec_desc = p->orender_desc;
            p->last_objs = -1;
            p->last_dnorm = 1;
        } else {
            if (p->native && p->native->f)
                mp_filter_reset(p->native->f);
            /* Hide the whole spatial overlay (wireframe cube included) while we
             * decode natively — nothing is being spatialized — and drop the stale
             * scene so it does not linger. The user's overlay on/off preference is
             * preserved; spatial mode repopulates it. */
            p->dl->overlay_set_rendering(0);
            p->dl->overlay_clear();
        }
        p->active_path = path;
    }

    if (host)
        process_host(da, p);
    else
        process_spatial(da, p, probe_host);
}

static void ad_orender_reset(struct mp_filter *da)
{
    struct priv *p = da->priv;
    if (p->renderer)
        p->dl->reset(p->renderer);
    p->header_pending = p->engine_only;
    heard_map_clear(p);
    forget_units(p);
    if (p->native && p->native->f)
        mp_filter_reset(p->native->f);
    clear_probe_packets(p);
    p->checked_spatial = false;
    p->active_path = PATH_NONE;
    if (p->engine_only)
        p->force_host = p->gave_up = false; // the layout may be another one now
    /* A seek past the EOF: the engine reset above discarded what was left. */
    p->draining = false;
    mp_frame_unref(&p->eof_frame);
}

static void ad_orender_destroy(struct mp_filter *da)
{
    struct priv *p = da->priv;
    clear_probe_packets(p);
    forget_units(p);
    if (p->engine_errors)
        report_engine_errors(da, p, true);
    /* The native child is a talloc child of `da` and is freed with it; the
     * engine is an FFI handle we must release explicitly. The codec profile
     * buffer is a talloc child of p->codec (not of `da`), so it correctly
     * outlives this filter — see the profile_buf note in struct priv. */
    if (p->renderer) {
        p->dl->destroy(p->renderer);
        p->renderer = NULL;
    }
}

static const struct mp_filter_info ad_orender_filter = {
    .name = "ad_orender",
    .priv_size = sizeof(struct priv),
    .process = ad_orender_process,
    .reset = ad_orender_reset,
    .destroy = ad_orender_destroy,
};

static struct mp_decoder *create(struct mp_filter *parent,
                                 struct mp_codec_params *codec,
                                 const char *decoder)
{
    if (!codec->codec ||
        (strcmp(codec->codec, "truehd") != 0 && strcmp(codec->codec, "eac3") != 0 &&
         strcmp(codec->codec, "ac3") != 0 && strcmp(codec->codec, "dts") != 0 &&
         strcmp(codec->codec, "iamf") != 0 && strcmp(codec->codec, "opy") != 0))
        return NULL;

    /* IAMF extradata is the IAConfigurationBox payload: version 1, a leb128
     * size, then the descriptor OBUs the bridge reads. */
    const uint8_t *header = NULL;
    size_t header_len = 0;
    if (strcmp(codec->codec, "iamf") == 0) {
        const uint8_t *x = codec->extradata;
        int x_len = codec->extradata_size;
        uint64_t size = 0;
        int at = 1;
        for (int shift = 0; x && at < x_len && shift < 56; shift += 7) {
            uint8_t byte = x[at++];
            size |= (uint64_t)(byte & 0x7f) << shift;
            if (!(byte & 0x80))
                break;
        }
        if (!x || x_len < 2 || x[0] != 1 || size == 0 || size > (uint64_t)(x_len - at)) {
            mp_err(parent->log, "IAMF track without a usable configuration "
                                "(CodecPrivate must be IAConfigurationBox "
                                "version 1)\n");
            return NULL;
        }
        header = x + at;
        header_len = size;
    }

    /* The bridge reads this one as it is, or nearly so. */
    uint8_t *own_header = NULL;
    bool long_units = strcmp(codec->codec, "opy") == 0;
    if (long_units) {
        header = codec->extradata;
        header_len = codec->extradata_size;
        if (!header || !header_len) {
            mp_err(parent->log, "OPY track without a header "
                                "(CodecPrivate)\n");
            return NULL;
        }
        if (codec->presentation > 0) {
            /* The engine takes the choice of a presentation from its
             * configuration only, when it starts, so it can not be told which
             * one this track is. Instead, the bridge gets a header that lists no
             * other. The configuration then changes nothing: if it asks for a
             * presentation that is not there, the bridge plays the first one. */
            bstr chosen = opy_select_presentation(NULL,
                (bstr){codec->extradata, codec->extradata_size},
                codec->presentation - 1);
            if (!chosen.len) {
                mp_err(parent->log, "OPY track without its "
                                    "presentation %d\n", codec->presentation);
                return NULL;
            }
            header = own_header = chosen.start;
            header_len = chosen.len;
        }
    }

    struct mp_filter *da = mp_filter_create(parent, &ad_orender_filter);
    if (!da) {
        talloc_free(own_header);
        return NULL;
    }
    talloc_steal(da, own_header);

    mp_filter_add_pin(da, MP_PIN_IN, "in");
    mp_filter_add_pin(da, MP_PIN_OUT, "out");

    da->log = mp_log_new(da, parent->log, NULL);

    struct priv *p = da->priv;
    p->log = da->log;
    p->codec = codec;
    p->pool = mp_aframe_pool_create(p);
    p->sample_rate = codec->samplerate;
    p->active_path = PATH_NONE;
    p->source_spatial = codec_is_spatial_hint(codec);
    p->engine_only = header != NULL;
    p->header = header;
    p->header_len = header_len;
    p->header_pending = p->engine_only;
    p->long_units = long_units;
    p->units_end = p->block_end = MP_NOPTS_VALUE;
    p->pts_tolerance = LONG_UNIT_TOLERANCE;
    p->pts_drift = LONG_UNIT_DRIFT;
    if (long_units && codec->native_tb_den > 0) {
        double tick = codec->native_tb_num / (double)codec->native_tb_den;
        p->pts_tolerance = MPMAX(p->pts_tolerance, tick);
        p->pts_drift = MPMAX(p->pts_drift, tick);
    }
    /* The hint is provisional: routing follows the *decoded* fact (the
     * engine's has_objects is live), so classification only happens once the
     * bridge has produced frames. A container-profiled DTS:X track whose
     * presentation is fixed channels (no dynamic objects) must still probe
     * and fall back to the native path in host mode — terminally trusting
     * the hint here left the embedded engine passing through silence
     * forever (channel-object contract, phase 5). */
    p->source_classified = false;
    if (p->engine_only) {
        /* Nothing to classify and nothing to fall back to: these always
         * render through the engine (the bridge renders every IAMF mix to a
         * bed the engine then places), whatever the live channel mode says. */
        p->source_spatial = true;
        p->source_classified = true;
    }
    p->public.f = da;

    MP_VERBOSE(da, "input profile: %s (early spatial=%s)\n",
               codec->codec_profile ? codec->codec_profile : "unknown",
               p->source_spatial ? "yes" : "no");

    struct ad_orender_params *opts =
        mp_get_config_group(da, da->global, &ad_orender_conf);
    p->host_decoder_idx = opts->host_decoder_idx;

    /* Load liborender (once per process; later calls hit the cache). On
     * failure keep the all-stubs table so every call below stays valid;
     * create() then returns NULL and the force_host path takes over. */
    p->dl = orender_dl_get(da->global, da->log);
    if (!p->dl) {
        MP_ERR(da, "liborender unavailable (%s) — decoding natively. Install "
                   "the engine library (Omniphony Studio deploys it), place it "
                   "next to mpv, or point --ad-orender-library at it.\n",
               orender_dl_error());
        p->dl = orender_dl_stubs();
    }

    OrenderConfig cfg = {
        .sample_rate         = p->sample_rate,
        /* NULL → liborender resolves the shared omniphony config; these only
         * override it for this mpv invocation. OSC: --ad-orender-osc forces it
         * on, otherwise osc_enabled=0 lets liborender follow render.osc. Ports/
         * host/bind 0/NULL fall back to the config then the built-in defaults. */
        .config_yaml_path    = nz(opts->config_path),
        .speaker_layout_path = NULL,
        .bridge_path         = nz(opts->bridge_path),
        /* Tell the bridge which codec the raw access units carry: its raw
         * transport has no data-type byte to distinguish the supported
         * codecs from each other. */
        .codec               = codec->codec,
        .osc_enabled         = opts->osc ? 1 : 0,
        .osc_port_in         = (uint16_t)opts->osc_rx_port,
        .osc_port_out        = (uint16_t)opts->osc_port,
        .osc_bind            = nz(opts->osc_bind),
        .osc_host            = nz(opts->osc_monitor_target),
    };

    p->renderer = p->dl->create(&cfg);
    if (p->engine_only) {
        /* Without a native decoder to go on with, say so now: the player then
         * plays the file without this track. */
        if (!p->renderer) {
            MP_ERR(da, "orender_create failed, and nothing else decodes '%s'; "
                       "the reason is on stderr (if no decoder bridge loaded, "
                       "see render.bridge_paths in your omniphony config or "
                       "--ad-orender-bridge-path)\n", codec->codec);
        } else if (!build_chmap(p) && p->chmap.num == 0) {
            no_output_chmap(da, p);
        }
        if (!p->renderer || p->force_host) {
            talloc_free(da);
            return NULL;
        }
    }
    if (!p->renderer) {
        /* The engine could not start (e.g. no decoder bridge loaded from
         * render.bridge_paths). Rather than leave the track with no decoder at
         * all, stay selected and decode natively for the whole session (host).
         * Spatial is impossible until the config is fixed and mpv restarted,
         * but audio still plays. */
#ifdef _WIN32
        MP_ERR(da, "orender_create failed — decoding natively; the reason "
                   "is on stderr. If no decoder bridge loaded, list the bridge "
                   "libraries in render.bridge_paths in your omniphony config "
                   "(%%ProgramData%%\\omniphony\\config.yaml) or in --ad-orender-bridge-path "
                   "(a path list), or leave both unset to load every bridge "
                   "found next to mpv or in the engine's plugin folders.\n");
#else
        MP_ERR(da, "orender_create failed — decoding natively; the reason "
                   "is on stderr. If no decoder bridge loaded, list the bridge "
                   "libraries in render.bridge_paths in your omniphony config "
                   "(~/.config/omniphony/config.yaml) or in --ad-orender-bridge-path "
                   "(a path list), or leave both unset to load every bridge "
                   "found next to mpv or in the engine's plugin folders.\n");
#endif
        p->force_host = true;
    }

    /* Let the user's decode_thread option (Studio, config.yaml) decide whether
     * the engine decodes on a thread of its own. Only an engine that hands
     * back each packet's timestamp with its audio (ABI minor >= 11) is asked:
     * this decoder stamps its output with those and drains at EOF. */
    if (p->renderer && p->dl->have_output_packet_pts) {
        p->decode_thread_live =
            p->dl->set_option(p->renderer, "decode_thread", "live") == 0;
        MP_VERBOSE(da, "decode thread: %s\n", p->decode_thread_live
                   ? "follows the decode_thread option" : "not offered");
    }

    /* Let the engine hold packets back while an option of the user's needs to
     * know what comes next (object_curves), on the same grounds; never on a
     * live source, where half a second is not there to be read (an engine
     * older than ABI minor 13 answers -1 for the unknown key). Not for OPY
     * either: its units are put at their time by what each call gives back, so
     * none may come back later, or two at once. */
    if (p->renderer && p->dl->have_output_packet_pts && !p->long_units) {
        bool offered = p->dl->set_option(p->renderer, "look_ahead",
                                         codec->live ? "off" : "live") == 0;
        p->look_ahead_live = offered && !codec->live;
        MP_VERBOSE(da, "look-ahead: %s\n", !offered ? "not offered" :
                   codec->live ? "off, live source" : "follows the user's options");
    }

    /* Tell the engine where the listener is, so Studio can follow the sound
     * (ABI minor >= 12; an older engine answers -1 for the unknown key). The
     * first report, 0, is right: nothing has been heard yet. */
    heard_map_clear(p);
    if (p->renderer && p->dl->have_set_option) {
        p->heard_supported = p->dl->set_option(p->renderer, "heard_us", "0") == 0;
        MP_VERBOSE(da, "heard position: %s\n", p->heard_supported
                   ? "reported to the engine" : "not offered");
    }

    /* Per-invocation override of the engine's initial channel render mode.
     * Option values: 0=auto (keep the engine's mode, spatial at start), 1=host,
     * 2=spatial (direct/virtual are legacy aliases of spatial). FFI mode codes:
     * 0=host, 1=spatial — so `value - 1` maps host(1)→0 and spatial(2)→1.
     * Studio has no control for this mode. */
    if (p->renderer && opts->channel_mode_idx > 0)
        p->dl->set_channel_mode(p->renderer, opts->channel_mode_idx - 1);

    if (p->renderer)
        p->channels = p->dl->channel_count(p->renderer);

    /* Match the overlay's initial visibility to the starting mode, so it does not
     * flash the wireframe cube before the first packet picks the path. */
    bool start_host = p->force_host || !p->renderer ||
                      (!p->source_spatial && p->dl->channel_mode(p->renderer) != 1);
    p->dl->overlay_set_rendering(start_host ? 0 : 1);

    /* Official-cased codec name. No "(orender)" suffix: the decoder already shows
     * up as the trailing "[orender]" bracket (codec != decoder). The Atmos /
     * DTS:X detail lands in the profile bracket built by refresh_codec_profile. */
    if (strcmp(codec->codec, "eac3") == 0)
        p->orender_desc = "E-AC-3";
    else if (strcmp(codec->codec, "ac3") == 0)
        p->orender_desc = "AC-3";
    else if (strcmp(codec->codec, "dts") == 0)
        p->orender_desc = "DTS";
    else if (strcmp(codec->codec, "iamf") == 0)
        p->orender_desc = "IAMF";
    else if (strcmp(codec->codec, "opy") == 0)
        p->orender_desc = "OPY";
    else
        p->orender_desc = "TrueHD";
    codec->codec_desc = p->orender_desc;

    /* Impossible sentinels (real: objs >=0, dnorm <=0 or INT32_MIN) so the first
     * decoded spatial frame always publishes a codec profile. */
    p->last_objs = -1;
    p->last_dnorm = 1;

    return &p->public;
}

static void add_decoders(struct mp_decoder_list *list)
{
    mp_add_decoder(list, "truehd", "orender",
                   "Spatial audio via liborender (VBAP object rendering)");
    mp_add_decoder(list, "eac3", "orender",
                   "Spatial audio via liborender (VBAP object rendering)");
    mp_add_decoder(list, "ac3", "orender",
                   "Spatial audio via liborender (VBAP object rendering)");
    mp_add_decoder(list, "dts", "orender",
                   "Spatial audio via liborender (VBAP object rendering)");
    mp_add_decoder(list, "iamf", "orender",
                   "Spatial audio via liborender (VBAP object rendering)");
    mp_add_decoder(list, "opy", "orender",
                   "Spatial audio via liborender (VBAP object rendering)");
}

const struct mp_decoder_fns ad_orender = {
    .create = create,
    .add_decoders = add_decoders,
};
