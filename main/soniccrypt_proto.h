/*
 * SonicCrypt v2 — Cross-Device High-Frequency Sine Text & Micro-Image Crypto Modem
 *
 * Self-contained C99 / C++20 single-header engine shared across:
 *   1. ESP32-S3-Touch-AMOLED-2.06 (ESP-Brookesia Watch OS)
 *   2. AIcam (ESP32-P4-EYE AI Vision OS)
 *   3. P4 Display (Guition JC4880P443C 4.3" Voice & Vision OS)
 *   4. GameOS (ESP32-P4 Launcher relocatable .papp v2 app)
 *
 * Features:
 *   - NIST FIPS-197 AES-128-CTR + FIPS-180-4 SHA-256 keyed MAC + CRC-16-CCITT
 *   - 3 Orthogonal High-Sine 16-MFSK Bands:
 *       * SC_BAND_CROSS_6K    (4.75 - 7.25 kHz)  -> Universal 16k / 24k / 48k cross-board link
 *       * SC_BAND_HIGH_9K     (7.50 - 11.25 kHz) -> High whistle 24k / 48k & phone voice memos
 *       * SC_BAND_STEALTH_16K (14.6 - 18.38 kHz) -> Near-ultrasonic stealth 48k link
 *   - Encrypted Text packets (0xA5) + Progressive 4-Chunk 24x24 4-Color Image packets (0xA6)
 *   - Adaptive RGB565 -> 24x24 4-color palette extractor + Floyd-Steinberg ditherer
 *   - Standard RIFF/WAV (16-bit PCM) & 24-bit BMP (96x96 upscaled) serializers
 */

#pragma once

#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#ifndef SC_NO_STDIO
#include <stdio.h>
#endif

#ifdef __cplusplus
extern "C" {
#endif

#define SC_MAGIC_TEXT          0xA5U
#define SC_MAGIC_IMG           0xA6U

#define SC_MAX_TEXT_LEN        28U
#define SC_MAX_KEY_LEN         24U
#define SC_MAX_PKT_BYTES       54U

#define SC_IMG_W               24
#define SC_IMG_H               24
#define SC_IMG_ROW_BYTES       6   /* 24 px * 2 bits/px = 48 bits = 6 bytes/row */
#define SC_IMG_DATA_BYTES      144 /* 24 rows * 6 bytes/row */
#define SC_IMG_CHUNKS          4   /* 6 rows (36 bytes) per chunk */
#define SC_IMG_ROWS_PER_CHUNK  6

#define SC_FFT_N               1024
#define SC_WF_BINS             90

#define SC_SYM_REPEAT          16
#define SC_SYM_SYNC_B          17
#define SC_SYM_END             18
#define SC_SYM_SYNC_A          19
#define SC_TOTAL_SYMBOLS       20

typedef enum {
    SC_BAND_CROSS_6K    = 0, /* 4750 .. 7250 Hz  (works @ 16 kHz, 24 kHz, 48 kHz!) */
    SC_BAND_HIGH_9K     = 1, /* 7500 .. 11250 Hz (works @ 24 kHz, 48 kHz)          */
    SC_BAND_STEALTH_16K = 2, /* 14625.. 18375 Hz (works @ 48 kHz near-ultrasonic)  */
    SC_BAND_COUNT       = 3
} sc_band_t;

typedef enum {
    SC_RX_IDLE        = 0,
    SC_RX_SYNCING     = 1,
    SC_RX_TEXT_OK     = 2,
    SC_RX_IMG_PARTIAL = 3,
    SC_RX_IMG_OK      = 4,
    SC_RX_WRONG_KEY   = 5,
    SC_RX_CRC_ERR     = 6
} sc_rx_status_t;

typedef struct {
    uint16_t palette[4];               /* RGB565 colors: [0]=black, [1..3]=custom */
    uint8_t  pixels[SC_IMG_DATA_BYTES];/* 2 bpp packed: 4 pixels per byte (MSB first) */
} sc_image24_t;

typedef struct {
    int     state;
    int     candidate_sym;
    int     dwell_hops;
    int     committed_sym;
    int     prev_nibble;
    int     quiet_hops;
    uint8_t nibbles[SC_MAX_PKT_BYTES * 2 + 4];
    size_t  nibble_count;
} sc_band_decoder_t;

typedef struct {
    uint32_t          sample_rate;
    uint16_t          hop_size;
    uint16_t          ring_fill;
    sc_band_t         display_band;
    float             hann[SC_FFT_N];
    float             ring[SC_FFT_N];
    float             fft_re[SC_FFT_N];
    float             fft_im[SC_FFT_N];
    float             mag[SC_FFT_N / 2];
    sc_band_decoder_t dec[SC_BAND_COUNT];

    /* Latest RX output state */
    sc_rx_status_t    status;
    sc_band_t         last_rx_band;
    uint16_t          peak_freq_hz;
    float             peak_snr;
    uint8_t           rx_nibbles;
    uint32_t          text_rx_count;
    uint32_t          img_rx_count;
    char              last_text[SC_MAX_TEXT_LEN + 1];
    char              cipher_preview[28];

    /* Progressive image assembly */
    uint16_t          rx_img_id;
    uint8_t           rx_img_chunk_mask; /* bits 0..3 -> 0x0F when complete */
    sc_image24_t      rx_img;

    uint8_t           wf_row[SC_WF_BINS];
    uint32_t          wf_seq;
} sc_rx_modem_t;

/* ============================================================================
 * 1. Compact Portable FIPS-180-4 SHA-256 & FIPS-197 AES-128-CTR + CRC-16
 * ============================================================================ */

static inline uint16_t sc_crc16_ccitt(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFFU;
    for (size_t i = 0; i < len; ++i) {
        crc ^= (uint16_t)data[i] << 8;
        for (int b = 0; b < 8; ++b) {
            crc = (crc & 0x8000U) ? (uint16_t)((crc << 1) ^ 0x1021U) : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

static inline uint32_t sc_rotr32(uint32_t x, uint32_t n)
{
    return (x >> n) | (x << (32U - n));
}

static inline void sc_sha256(const uint8_t *data, size_t len, uint8_t out32[32])
{
    static const uint32_t K[64] = {
        0x428a2f98U,0x71374491U,0xb5c0fbcfU,0xe9b5dba5U,0x3956c25bU,0x59f111f1U,0x923f82a4U,0xab1c5ed5U,
        0xd807aa98U,0x12835b01U,0x243185beU,0x550c7dc3U,0x72be5d74U,0x80deb1feU,0x9bdc06a7U,0xc19bf174U,
        0xe49b69c1U,0xefbe4786U,0x0fc19dc6U,0x240ca1ccU,0x2de92c6fU,0x4a7484aaU,0x5cb0a9dcU,0x76f988daU,
        0x983e5152U,0xa831c66dU,0xb00327c8U,0xbf597fc7U,0xc6e00bf3U,0xd5a79147U,0x06ca6351U,0x14292967U,
        0x27b70a85U,0x2e1b2138U,0x4d2c6dfcU,0x53380d13U,0x650a7354U,0x766a0abbU,0x81c2c92eU,0x92722c85U,
        0xa2bfe8a1U,0xa81a664bU,0xc24b8b70U,0xc76c51a3U,0xd192e819U,0xd6990624U,0xf40e3585U,0x106aa070U,
        0x19a4c116U,0x1e376c08U,0x2748774cU,0x34b0bcb5U,0x391c0cb3U,0x4ed8aa4aU,0x5b9cca4fU,0x682e6ff3U,
        0x748f82eeU,0x78a5636fU,0x84c87814U,0x8cc70208U,0x90befffaU,0xa4506cebU,0xbef9a3f7U,0xc67178f2U
    };
    uint32_t h[8] = {
        0x6a09e667U,0xbb67ae85U,0x3c6ef372U,0xa54ff53aU,
        0x510e527fU,0x9b05688cU,0x1f83d9abU,0x5be0cd19U
    };

    size_t total_blocks = ((len + 9U + 63U) / 64U);
    uint64_t bit_len = (uint64_t)len * 8ULL;

    for (size_t blk = 0; blk < total_blocks; ++blk) {
        uint8_t chunk[64];
        memset(chunk, 0, sizeof(chunk));
        size_t base = blk * 64U;
        for (size_t i = 0; i < 64U; ++i) {
            if (base + i < len) {
                chunk[i] = data[base + i];
            } else if (base + i == len) {
                chunk[i] = 0x80U;
            }
        }
        if (blk + 1U == total_blocks) {
            for (int i = 0; i < 8; ++i) {
                chunk[63 - i] = (uint8_t)((bit_len >> (i * 8)) & 0xFFU);
            }
        }

        uint32_t w[64];
        for (int i = 0; i < 16; ++i) {
            w[i] = ((uint32_t)chunk[i * 4] << 24) | ((uint32_t)chunk[i * 4 + 1] << 16) |
                   ((uint32_t)chunk[i * 4 + 2] << 8) | (uint32_t)chunk[i * 4 + 3];
        }
        for (int i = 16; i < 64; ++i) {
            uint32_t s0 = sc_rotr32(w[i - 15], 7) ^ sc_rotr32(w[i - 15], 18) ^ (w[i - 15] >> 3);
            uint32_t s1 = sc_rotr32(w[i - 2], 17) ^ sc_rotr32(w[i - 2], 19) ^ (w[i - 2] >> 10);
            w[i] = w[i - 16] + s0 + w[i - 7] + s1;
        }

        uint32_t a = h[0], b = h[1], c = h[2], d = h[3];
        uint32_t e = h[4], f = h[5], g = h[6], hh = h[7];
        for (int i = 0; i < 64; ++i) {
            uint32_t S1 = sc_rotr32(e, 6) ^ sc_rotr32(e, 11) ^ sc_rotr32(e, 25);
            uint32_t ch = (e & f) ^ ((~e) & g);
            uint32_t temp1 = hh + S1 + ch + K[i] + w[i];
            uint32_t S0 = sc_rotr32(a, 2) ^ sc_rotr32(a, 13) ^ sc_rotr32(a, 22);
            uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
            uint32_t temp2 = S0 + maj;
            hh = g; g = f; f = e; e = d + temp1;
            d = c; c = b; b = a; a = temp1 + temp2;
        }
        h[0] += a; h[1] += b; h[2] += c; h[3] += d;
        h[4] += e; h[5] += f; h[6] += g; h[7] += hh;
    }

    for (int i = 0; i < 8; ++i) {
        out32[i * 4]     = (uint8_t)((h[i] >> 24) & 0xFFU);
        out32[i * 4 + 1] = (uint8_t)((h[i] >> 16) & 0xFFU);
        out32[i * 4 + 2] = (uint8_t)((h[i] >> 8) & 0xFFU);
        out32[i * 4 + 3] = (uint8_t)(h[i] & 0xFFU);
    }
}

static inline uint8_t sc_gf_xtime(uint8_t x)
{
    return (uint8_t)((x << 1) ^ (((x >> 7) & 1U) * 0x1BU));
}

static inline void sc_aes128_encrypt_block(const uint8_t key16[16], const uint8_t in16[16], uint8_t out16[16])
{
    static const uint8_t SBOX[256] = {
        0x63,0x7c,0x77,0x7b,0xf2,0x6b,0x6f,0xc5,0x30,0x01,0x67,0x2b,0xfe,0xd7,0xab,0x76,
        0xca,0x82,0xc9,0x7d,0xfa,0x59,0x47,0xf0,0xad,0xd4,0xa2,0xaf,0x9c,0xa4,0x72,0xc0,
        0xb7,0xfd,0x93,0x26,0x36,0x3f,0xf7,0xcc,0x34,0xa5,0xe5,0xf1,0x71,0xd8,0x31,0x15,
        0x04,0xc7,0x23,0xc3,0x18,0x96,0x05,0x9a,0x07,0x12,0x80,0xe2,0xeb,0x27,0xb2,0x75,
        0x09,0x83,0x2c,0x1a,0x1b,0x6e,0x5a,0xa0,0x52,0x3b,0xd6,0xb3,0x29,0xe3,0x2f,0x84,
        0x53,0xd1,0x00,0xed,0x20,0xfc,0xb1,0x5b,0x6a,0xcb,0xbe,0x39,0x4a,0x4c,0x58,0xcf,
        0xd0,0xef,0xaa,0xfb,0x43,0x4d,0x33,0x85,0x45,0xf9,0x02,0x7f,0x50,0x3c,0x9f,0xa8,
        0x51,0xa3,0x40,0x8f,0x92,0x9d,0x38,0xf5,0xbc,0xb6,0xda,0x21,0x10,0xff,0xf3,0xd2,
        0xcd,0x0c,0x13,0xec,0x5f,0x97,0x44,0x17,0xc4,0xa7,0x7e,0x3d,0x64,0x5d,0x19,0x73,
        0x60,0x81,0x4f,0xdc,0x22,0x2a,0x90,0x88,0x46,0xee,0xb8,0x14,0xde,0x5e,0x0b,0xdb,
        0xe0,0x32,0x3a,0x0a,0x49,0x06,0x24,0x5c,0xc2,0xd3,0xac,0x62,0x91,0x95,0xe4,0x79,
        0xe7,0xc8,0x37,0x6d,0x8d,0xd5,0x4e,0xa9,0x6c,0x56,0xf4,0xea,0x65,0x7a,0xae,0x08,
        0xba,0x78,0x25,0x2e,0x1c,0xa6,0xb4,0xc6,0xe8,0xdd,0x74,0x1f,0x4b,0xbd,0x8b,0x8a,
        0x70,0x3e,0xb5,0x66,0x48,0x03,0xf6,0x0e,0x61,0x35,0x57,0xb9,0x86,0xc1,0x1d,0x9e,
        0xe1,0xf8,0x98,0x11,0x69,0xd9,0x8e,0x94,0x9b,0x1e,0x87,0xe9,0xce,0x55,0x28,0xdf,
        0x8c,0xa1,0x89,0x0d,0xbf,0xe6,0x42,0x68,0x41,0x99,0x2d,0x0f,0xb0,0x54,0xbb,0x16
    };
    static const uint8_t RCON[11] = {0x00,0x01,0x02,0x04,0x08,0x10,0x20,0x40,0x80,0x1B,0x36};

    uint8_t rk[176];
    memcpy(rk, key16, 16);
    for (int i = 4; i < 44; ++i) {
        uint8_t tmp[4];
        memcpy(tmp, rk + (i - 1) * 4, 4);
        if ((i & 3) == 0) {
            uint8_t t = tmp[0];
            tmp[0] = SBOX[tmp[1]] ^ RCON[i >> 2];
            tmp[1] = SBOX[tmp[2]];
            tmp[2] = SBOX[tmp[3]];
            tmp[3] = SBOX[t];
        }
        for (int j = 0; j < 4; ++j) {
            rk[i * 4 + j] = rk[(i - 4) * 4 + j] ^ tmp[j];
        }
    }

    uint8_t s[16];
    for (int i = 0; i < 16; ++i) {
        s[i] = in16[i] ^ rk[i];
    }

    for (int round = 1; round <= 10; ++round) {
        for (int i = 0; i < 16; ++i) {
            s[i] = SBOX[s[i]];
        }
        uint8_t t;
        t = s[1]; s[1] = s[5]; s[5] = s[9]; s[9] = s[13]; s[13] = t;
        t = s[2]; s[2] = s[10]; s[10] = t; t = s[6]; s[6] = s[14]; s[14] = t;
        t = s[15]; s[15] = s[11]; s[11] = s[7]; s[7] = s[3]; s[3] = t;

        if (round < 10) {
            for (int c = 0; c < 4; ++c) {
                uint8_t *col = s + c * 4;
                uint8_t a0 = col[0], a1 = col[1], a2 = col[2], a3 = col[3];
                uint8_t tm = a0 ^ a1 ^ a2 ^ a3;
                col[0] ^= tm ^ sc_gf_xtime(a0 ^ a1);
                col[1] ^= tm ^ sc_gf_xtime(a1 ^ a2);
                col[2] ^= tm ^ sc_gf_xtime(a2 ^ a3);
                col[3] ^= tm ^ sc_gf_xtime(a3 ^ a0);
            }
        }
        for (int i = 0; i < 16; ++i) {
            s[i] ^= rk[round * 16 + i];
        }
    }
    memcpy(out16, s, 16);
}

static inline void sc_derive_keys(const char *passphrase, uint8_t enc_key[16], uint8_t mac_key[16])
{
    uint8_t buf[64];
    memset(buf, 0, sizeof(buf));
    const char prefix[] = "SonicCrypt-v1|";
    memcpy(buf, prefix, 14);
    size_t plen = 0;
    if (passphrase != NULL) {
        while (passphrase[plen] != '\0' && (14U + plen) < sizeof(buf)) {
            buf[14U + plen] = (uint8_t)passphrase[plen];
            ++plen;
        }
    }
    uint8_t digest[32];
    sc_sha256(buf, 14U + plen, digest);
    memcpy(enc_key, digest, 16);
    memcpy(mac_key, digest + 16, 16);
}

static inline void sc_auth_tag2(const uint8_t mac_key[16], const uint8_t *data, size_t len, uint8_t tag2[2])
{
    uint8_t buf[16 + SC_MAX_PKT_BYTES];
    size_t cl = (len > SC_MAX_PKT_BYTES) ? SC_MAX_PKT_BYTES : len;
    memcpy(buf, mac_key, 16);
    memcpy(buf + 16, data, cl);
    uint8_t digest[32];
    sc_sha256(buf, 16U + cl, digest);
    tag2[0] = digest[0] ^ digest[16];
    tag2[1] = digest[1] ^ digest[17];
}

static inline void sc_aes128_ctr_xcrypt(
    const uint8_t enc_key[16], const uint8_t nonce3[3], uint8_t tag_byte,
    const uint8_t *in, uint8_t *out, size_t len
)
{
    uint8_t ctr[16] = {
        'S','C','R','Y','P','T','0','1',
        nonce3[0], nonce3[1], nonce3[2], tag_byte,
        0, 0, 0, 1
    };
    uint8_t ks[16];
    for (size_t i = 0; i < len; ++i) {
        if ((i & 15U) == 0U) {
            sc_aes128_encrypt_block(enc_key, ctr, ks);
            if (++ctr[15] == 0U) {
                ++ctr[14];
            }
        }
        out[i] = in[i] ^ ks[i & 15U];
    }
}

/* ============================================================================
 * 2. Encrypted Text (0xA5) & 4-Chunk 24x24 Color Image (0xA6) Packets
 * ============================================================================ */

static inline size_t sc_build_text_packet(
    const char *plaintext, const char *passphrase, const uint8_t nonce3[3], uint8_t out_pkt[SC_MAX_PKT_BYTES]
)
{
    if (!plaintext || !nonce3 || !out_pkt) return 0;
    size_t slen = strlen(plaintext);
    if (slen == 0) return 0;
    uint8_t len = (uint8_t)((slen > SC_MAX_TEXT_LEN) ? SC_MAX_TEXT_LEN : slen);

    uint8_t enc_key[16], mac_key[16];
    sc_derive_keys(passphrase, enc_key, mac_key);

    out_pkt[0] = SC_MAGIC_TEXT;
    out_pkt[1] = len;
    out_pkt[2] = nonce3[0];
    out_pkt[3] = nonce3[1];
    out_pkt[4] = nonce3[2];

    sc_aes128_ctr_xcrypt(enc_key, nonce3, len, (const uint8_t *)plaintext, out_pkt + 5, len);

    uint8_t tag2[2];
    sc_auth_tag2(mac_key, out_pkt, 5U + len, tag2);
    out_pkt[5U + len] = tag2[0];
    out_pkt[6U + len] = tag2[1];

    uint16_t crc = sc_crc16_ccitt(out_pkt, 7U + len);
    out_pkt[7U + len] = (uint8_t)(crc >> 8);
    out_pkt[8U + len] = (uint8_t)(crc & 0xFFU);
    return 9U + len;
}

static inline size_t sc_build_image_chunk_packet(
    const sc_image24_t *img, uint16_t img_id, uint8_t chunk_idx, const char *passphrase,
    uint8_t out_pkt[SC_MAX_PKT_BYTES]
)
{
    if (!img || !out_pkt || chunk_idx >= SC_IMG_CHUNKS) return 0;

    uint8_t enc_key[16], mac_key[16];
    sc_derive_keys(passphrase, enc_key, mac_key);

    out_pkt[0] = SC_MAGIC_IMG;
    out_pkt[1] = (uint8_t)((chunk_idx << 4) | SC_IMG_CHUNKS);
    out_pkt[2] = (uint8_t)(img_id >> 8);
    out_pkt[3] = (uint8_t)(img_id & 0xFFU);

    uint8_t plain[42];
    size_t plen = 0;
    if (chunk_idx == 0U) {
        for (int p = 1; p <= 3; ++p) {
            plain[plen++] = (uint8_t)(img->palette[p] >> 8);
            plain[plen++] = (uint8_t)(img->palette[p] & 0xFFU);
        }
    }
    const size_t row_off = (size_t)chunk_idx * SC_IMG_ROWS_PER_CHUNK * SC_IMG_ROW_BYTES;
    memcpy(plain + plen, img->pixels + row_off, SC_IMG_ROWS_PER_CHUNK * SC_IMG_ROW_BYTES);
    plen += SC_IMG_ROWS_PER_CHUNK * SC_IMG_ROW_BYTES;

    uint8_t nonce3[3] = { out_pkt[2], out_pkt[3], (uint8_t)(0x80U | chunk_idx) };
    sc_aes128_ctr_xcrypt(enc_key, nonce3, out_pkt[1], plain, out_pkt + 4, plen);

    uint8_t tag2[2];
    sc_auth_tag2(mac_key, out_pkt, 4U + plen, tag2);
    out_pkt[4U + plen] = tag2[0];
    out_pkt[5U + plen] = tag2[1];

    uint16_t crc = sc_crc16_ccitt(out_pkt, 6U + plen);
    out_pkt[6U + plen] = (uint8_t)(crc >> 8);
    out_pkt[7U + plen] = (uint8_t)(crc & 0xFFU);
    return 8U + plen;
}

static inline sc_rx_status_t sc_decode_packet(
    const uint8_t *pkt, size_t pkt_len, const char *passphrase,
    char out_text[SC_MAX_TEXT_LEN + 1],
    sc_image24_t *io_img, uint16_t *io_img_id, uint8_t *io_chunk_mask
)
{
    if (!pkt || pkt_len < 10U || pkt_len > SC_MAX_PKT_BYTES) return SC_RX_CRC_ERR;

    if (pkt[0] == SC_MAGIC_TEXT) {
        uint8_t mlen = pkt[1];
        if (mlen == 0U || mlen > SC_MAX_TEXT_LEN || (9U + mlen) != pkt_len) return SC_RX_CRC_ERR;
        uint16_t rx_crc = ((uint16_t)pkt[7U + mlen] << 8) | pkt[8U + mlen];
        if (rx_crc != sc_crc16_ccitt(pkt, 7U + mlen)) return SC_RX_CRC_ERR;

        uint8_t enc_key[16], mac_key[16], exp_tag[2];
        sc_derive_keys(passphrase, enc_key, mac_key);
        sc_auth_tag2(mac_key, pkt, 5U + mlen, exp_tag);
        if (pkt[5U + mlen] != exp_tag[0] || pkt[6U + mlen] != exp_tag[1]) return SC_RX_WRONG_KEY;

        if (out_text) {
            sc_aes128_ctr_xcrypt(enc_key, pkt + 2, mlen, pkt + 5, (uint8_t *)out_text, mlen);
            out_text[mlen] = '\0';
        }
        return SC_RX_TEXT_OK;
    }

    if (pkt[0] == SC_MAGIC_IMG) {
        uint8_t cidx = (uint8_t)(pkt[1] >> 4);
        uint8_t ctot = (uint8_t)(pkt[1] & 0x0FU);
        if (ctot != SC_IMG_CHUNKS || cidx >= SC_IMG_CHUNKS) return SC_RX_CRC_ERR;
        size_t plen = (cidx == 0U) ? 42U : 36U;
        if ((8U + plen) != pkt_len) return SC_RX_CRC_ERR;

        uint16_t rx_crc = ((uint16_t)pkt[6U + plen] << 8) | pkt[7U + plen];
        if (rx_crc != sc_crc16_ccitt(pkt, 6U + plen)) return SC_RX_CRC_ERR;

        uint8_t enc_key[16], mac_key[16], exp_tag[2];
        sc_derive_keys(passphrase, enc_key, mac_key);
        sc_auth_tag2(mac_key, pkt, 4U + plen, exp_tag);
        if (pkt[4U + plen] != exp_tag[0] || pkt[5U + plen] != exp_tag[1]) return SC_RX_WRONG_KEY;

        uint8_t plain[42];
        uint8_t nonce3[3] = { pkt[2], pkt[3], (uint8_t)(0x80U | cidx) };
        sc_aes128_ctr_xcrypt(enc_key, nonce3, pkt[1], pkt + 4, plain, plen);

        if (io_img && io_img_id && io_chunk_mask) {
            uint16_t new_id = ((uint16_t)pkt[2] << 8) | pkt[3];
            if (*io_img_id != new_id) {
                *io_img_id = new_id;
                *io_chunk_mask = 0;
                memset(io_img->pixels, 0, sizeof(io_img->pixels));
                io_img->palette[0] = 0x0000U;
                if (cidx != 0U) {
                    /* Default fallback cyan/gold/white palette until chunk 0 arrives */
                    io_img->palette[1] = 0x073FU;
                    io_img->palette[2] = 0xFD20U;
                    io_img->palette[3] = 0xFFFFU;
                }
            }
            size_t off = 0;
            if (cidx == 0U) {
                io_img->palette[0] = 0x0000U;
                for (int p = 1; p <= 3; ++p) {
                    io_img->palette[p] = ((uint16_t)plain[off] << 8) | plain[off + 1];
                    off += 2;
                }
            }
            memcpy(
                io_img->pixels + (size_t)cidx * SC_IMG_ROWS_PER_CHUNK * SC_IMG_ROW_BYTES,
                plain + off,
                SC_IMG_ROWS_PER_CHUNK * SC_IMG_ROW_BYTES
            );
            *io_chunk_mask |= (uint8_t)(1U << cidx);
            return (*io_chunk_mask == 0x0FU) ? SC_RX_IMG_OK : SC_RX_IMG_PARTIAL;
        }
        return SC_RX_IMG_PARTIAL;
    }

    return SC_RX_CRC_ERR;
}

/* ============================================================================
 * 3. High-Sine Frequency Table, Synthesizer & Multi-Band 1024-FFT Receiver
 * ============================================================================ */

static inline const char *sc_band_short_name(sc_band_t band)
{
    switch (band) {
    case SC_BAND_CROSS_6K:    return "6k X-DEV";
    case SC_BAND_HIGH_9K:     return "9k HIGH";
    case SC_BAND_STEALTH_16K: return "16k ULT";
    default:                  return "6k";
    }
}

static inline float sc_symbol_freq_hz(sc_band_t band, int sym)
{
    float step = (band == SC_BAND_CROSS_6K) ? 125.0f : 187.5f;
    float base = (band == SC_BAND_CROSS_6K) ? 5000.0f :
                 (band == SC_BAND_HIGH_9K)  ? 7875.0f : 15000.0f;
    if (sym == SC_SYM_SYNC_A) return base - 2.0f * step;
    if (sym >= 0 && sym <= 18) return base + (float)sym * step;
    return 0.0f;
}

static inline sc_band_t sc_clamp_band_for_rate(sc_band_t band, uint32_t sample_rate)
{
    if (sample_rate < 22000U) return SC_BAND_CROSS_6K;
    if (sample_rate < 44100U && band == SC_BAND_STEALTH_16K) return SC_BAND_HIGH_9K;
    return band;
}

/* Append one modulated packet into pcm[cursor..max_samples-1]; returns new cursor */
static inline size_t sc_synth_packet_append(
    const uint8_t *pkt, size_t pkt_len, sc_band_t band, uint32_t sample_rate,
    int sym_ms, int sync_ms, int16_t *pcm, size_t cursor, size_t max_samples
)
{
    if (!pkt || pkt_len == 0 || !pcm || cursor >= max_samples) return cursor;
    band = sc_clamp_band_for_rate(band, sample_rate);

    int syms[2 + SC_MAX_PKT_BYTES * 2 + 1];
    size_t scnt = 0;
    syms[scnt++] = SC_SYM_SYNC_A;
    syms[scnt++] = SC_SYM_SYNC_B;

    int prev_n = -1;
    for (size_t i = 0; i < pkt_len; ++i) {
        int nibs[2] = { (int)((pkt[i] >> 4) & 0x0FU), (int)(pkt[i] & 0x0FU) };
        for (int k = 0; k < 2; ++k) {
            if (nibs[k] == prev_n) {
                syms[scnt++] = SC_SYM_REPEAT;
                prev_n = -2;
            } else {
                syms[scnt++] = nibs[k];
                prev_n = nibs[k];
            }
        }
    }
    syms[scnt++] = SC_SYM_END;

    const float pi_f = 3.14159265358979323846f;
    size_t lead_s = (sample_rate * 28U) / 1000U;
    size_t sync_s = (sample_rate * (uint32_t)sync_ms) / 1000U;
    size_t data_s = (sample_rate * (uint32_t)sym_ms) / 1000U;
    size_t ramp_s = (sample_rate * 4U) / 1000U;
    if (ramp_s < 6U) ramp_s = 6U;
    size_t tail_s = (sample_rate * 36U) / 1000U;

    for (size_t i = 0; i < lead_s && cursor < max_samples; ++i) pcm[cursor++] = 0;

    float phase = 0.0f;
    for (size_t s = 0; s < scnt && cursor < max_samples; ++s) {
        int sym = syms[s];
        bool is_ctrl = (sym == SC_SYM_SYNC_A || sym == SC_SYM_SYNC_B || sym == SC_SYM_END);
        size_t dur = is_ctrl ? sync_s : data_s;
        float freq = sc_symbol_freq_hz(band, sym);
        float dph = (2.0f * pi_f * freq) / (float)sample_rate;

        for (size_t n = 0; n < dur && cursor < max_samples; ++n) {
            float env = 1.0f;
            if (n < ramp_s) {
                env = 0.5f * (1.0f - cosf(pi_f * (float)n / (float)ramp_s));
            } else if (n + ramp_s > dur) {
                env = 0.5f * (1.0f - cosf(pi_f * (float)(dur - n) / (float)ramp_s));
            }
            pcm[cursor++] = (int16_t)(env * sinf(phase) * 25000.0f);
            phase += dph;
            if (phase >= 2.0f * pi_f) phase -= 2.0f * pi_f;
        }
    }

    for (size_t i = 0; i < tail_s && cursor < max_samples; ++i) pcm[cursor++] = 0;
    return cursor;
}

static inline size_t sc_synth_text_pcm(
    const char *plaintext, const char *passphrase, const uint8_t nonce3[3],
    sc_band_t band, uint32_t sample_rate,
    int16_t *pcm, size_t max_samples, char out_hex_preview[28]
)
{
    uint8_t pkt[SC_MAX_PKT_BYTES];
    size_t plen = sc_build_text_packet(plaintext, passphrase, nonce3, pkt);
    if (plen == 0) return 0;
    if (out_hex_preview) {
        static const char H[] = "0123456789ABCDEF";
        int p = 0;
        for (int i = 2; i < 5; ++i) {
            out_hex_preview[p++] = H[pkt[i] >> 4];
            out_hex_preview[p++] = H[pkt[i] & 15];
        }
        out_hex_preview[p++] = ':';
        for (size_t i = 5; i < 9 && i < plen; ++i) {
            out_hex_preview[p++] = H[pkt[i] >> 4];
            out_hex_preview[p++] = H[pkt[i] & 15];
        }
        out_hex_preview[p] = '\0';
    }
    return sc_synth_packet_append(pkt, plen, band, sample_rate, 60, 108, pcm, 0, max_samples);
}

static inline size_t sc_synth_image_pcm(
    const sc_image24_t *img, uint16_t img_id, const char *passphrase,
    sc_band_t band, uint32_t sample_rate,
    int16_t *pcm, size_t max_samples
)
{
    size_t cur = 0;
    for (uint8_t c = 0; c < SC_IMG_CHUNKS; ++c) {
        uint8_t pkt[SC_MAX_PKT_BYTES];
        size_t plen = sc_build_image_chunk_packet(img, img_id, c, passphrase, pkt);
        if (plen == 0) break;
        /* Fast 44 ms symbols / 92 ms syncs for crisp 4-chunk progressive image stream */
        cur = sc_synth_packet_append(pkt, plen, band, sample_rate, 44, 92, pcm, cur, max_samples);
    }
    return cur;
}

static inline void sc_fft1024(float *re, float *im)
{
    const int n = SC_FFT_N;
    for (int i = 1, j = 0; i < n; ++i) {
        int bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) {
            float tr = re[i]; re[i] = re[j]; re[j] = tr;
            float ti = im[i]; im[i] = im[j]; im[j] = ti;
        }
    }
    for (int len = 2; len <= n; len <<= 1) {
        float ang = -2.0f * 3.14159265358979323846f / (float)len;
        float wlr = cosf(ang), wli = sinf(ang);
        for (int i = 0; i < n; i += len) {
            float wr = 1.0f, wi = 0.0f;
            int half = len >> 1;
            for (int j = 0; j < half; ++j) {
                int u = i + j, v = u + half;
                float vr = re[v] * wr - im[v] * wi;
                float vi = re[v] * wi + im[v] * wr;
                re[v] = re[u] - vr;
                im[v] = im[u] - vi;
                re[u] += vr;
                im[u] += vi;
                float nwr = wr * wlr - wi * wli;
                wi = wr * wli + wi * wlr;
                wr = nwr;
            }
        }
    }
}

static inline void sc_rx_modem_init(sc_rx_modem_t *m, uint32_t sample_rate, sc_band_t display_band)
{
    if (!m) return;
    memset(m, 0, sizeof(*m));
    m->sample_rate = (sample_rate >= 8000U) ? sample_rate : 16000U;
    /* ~5.3..8.0 ms hop across all supported sample rates so 44ms image symbols get >=5.5 hops */
    m->hop_size = (m->sample_rate <= 20000U) ? 128U : 256U;
    m->display_band = sc_clamp_band_for_rate(display_band, m->sample_rate);
    for (int i = 0; i < SC_FFT_N; ++i) {
        m->hann[i] = 0.5f * (1.0f - cosf(2.0f * 3.14159265358979323846f * (float)i / (float)(SC_FFT_N - 1)));
    }
    for (int b = 0; b < SC_BAND_COUNT; ++b) {
        m->dec[b].candidate_sym = -1;
        m->dec[b].committed_sym = -1;
        m->dec[b].prev_nibble = -1;
    }
    m->rx_img.palette[0] = 0x0000U;
    m->rx_img.palette[1] = 0x073FU;
    m->rx_img.palette[2] = 0xFD20U;
    m->rx_img.palette[3] = 0xFFFFU;
}

static inline void sc_rx_process_hop(sc_rx_modem_t *m, const float *hop_samples, const char *passphrase)
{
    const uint16_t hop = m->hop_size;
    memmove(m->ring, m->ring + hop, (SC_FFT_N - hop) * sizeof(float));
    memcpy(m->ring + (SC_FFT_N - hop), hop_samples, hop * sizeof(float));

    float mean = 0.0f;
    for (int i = 0; i < SC_FFT_N; ++i) mean += m->ring[i];
    mean /= (float)SC_FFT_N;

    for (int i = 0; i < SC_FFT_N; ++i) {
        m->fft_re[i] = (m->ring[i] - mean) * m->hann[i];
        m->fft_im[i] = 0.0f;
    }
    sc_fft1024(m->fft_re, m->fft_im);

    for (int b = 0; b < SC_FFT_N / 2; ++b) {
        m->mag[b] = sqrtf(m->fft_re[b] * m->fft_re[b] + m->fft_im[b] * m->fft_im[b]);
    }
    m->mag[0] = 0.0f;
    m->mag[1] = 0.0f;

    const float hz_per_bin = (float)m->sample_rate / (float)SC_FFT_N;
    const sc_band_t ui_band = sc_clamp_band_for_rate(m->display_band, m->sample_rate);
    const float wf_min = (ui_band == SC_BAND_CROSS_6K) ? 4500.0f :
                         (ui_band == SC_BAND_HIGH_9K)  ? 7200.0f : 14300.0f;
    const float wf_span = (ui_band == SC_BAND_CROSS_6K) ? 3100.0f : 4500.0f;

    float peak_mag = 0.0f;
    uint16_t peak_hz = 0;
    for (int col = 0; col < SC_WF_BINS; ++col) {
        float fc = wf_min + ((float)col + 0.5f) * (wf_span / (float)SC_WF_BINS);
        int bi = (int)(fc / hz_per_bin + 0.5f);
        float mag = 0.0f;
        if (bi >= 2 && bi < (SC_FFT_N / 2 - 1)) {
            float nbr = 0.65f * (m->mag[bi - 1] + m->mag[bi + 1]);
            mag = (m->mag[bi] > nbr) ? m->mag[bi] : nbr;
            if (m->mag[bi] > peak_mag) {
                peak_mag = m->mag[bi];
                peak_hz = (uint16_t)(bi * hz_per_bin + 0.5f);
            }
        }
        float db = 20.0f * log10f(mag / 32.0f + 1e-6f);
        int sc = (int)((db + 62.0f) * 4.8f);
        m->wf_row[col] = (uint8_t)((sc < 0) ? 0 : ((sc > 255) ? 255 : sc));
    }
    ++m->wf_seq;

    const int max_band = (m->sample_rate >= 44100U) ? 2 : ((m->sample_rate >= 22000U) ? 1 : 0);
    const int dwell_needed = (m->sample_rate >= 44100U) ? 3 : 2;
    const int max_quiet = (m->sample_rate >= 44100U) ? 65 : 35;
    float best_snr_all = 0.0f;

    for (int bi = 0; bi <= max_band; ++bi) {
        sc_band_t band = (sc_band_t)bi;
        sc_band_decoder_t *dec = &m->dec[bi];

        int best_sym = -1;
        float best_e = 0.0f, sec_e = 0.0f, sum_e = 0.0f;
        for (int s = 0; s < SC_TOTAL_SYMBOLS; ++s) {
            int bin = (int)(sc_symbol_freq_hz(band, s) / hz_per_bin + 0.5f);
            float e = 0.0f;
            if (bin >= 2 && bin < (SC_FFT_N / 2 - 2)) {
                e = m->mag[bin] + 0.5f * (m->mag[bin - 1] + m->mag[bin + 1]);
            }
            sum_e += e;
            if (e > best_e) {
                sec_e = best_e;
                best_e = e;
                best_sym = s;
            } else if (e > sec_e) {
                sec_e = e;
            }
        }

        float rest = (sum_e - best_e - sec_e) / (float)(SC_TOTAL_SYMBOLS - 2);
        float snr = best_e / (rest + 0.015f);
        float dom = best_e / (sec_e + 0.01f);
        if (snr > best_snr_all) best_snr_all = snr;

        if (!(snr >= 3.6f && dom >= 1.28f && best_e >= 0.04f)) {
            dec->candidate_sym = -1;
            dec->dwell_hops = 0;
            if (dec->state != 0 && ++dec->quiet_hops > max_quiet) {
                dec->state = 0;
                dec->committed_sym = -1;
                dec->nibble_count = 0;
            }
            continue;
        }

        dec->quiet_hops = 0;
        if (best_sym == dec->candidate_sym) {
            ++dec->dwell_hops;
        } else {
            dec->candidate_sym = best_sym;
            dec->dwell_hops = 1;
        }
        if (dec->dwell_hops < dwell_needed || best_sym == dec->committed_sym) continue;
        dec->committed_sym = best_sym;

        if (best_sym == SC_SYM_SYNC_A) {
            dec->state = 1;
            dec->nibble_count = 0;
            dec->prev_nibble = -1;
            m->status = SC_RX_SYNCING;
            m->last_rx_band = band;
            m->rx_nibbles = 0;
        } else if (best_sym == SC_SYM_SYNC_B && dec->state == 1) {
            dec->state = 2;
            dec->nibble_count = 0;
            dec->prev_nibble = -1;
        } else if (best_sym == SC_SYM_END && dec->state == 2) {
            if (dec->nibble_count >= 20U && (dec->nibble_count & 1U) == 0U) {
                size_t nbytes = dec->nibble_count / 2U;
                if (nbytes > SC_MAX_PKT_BYTES) nbytes = SC_MAX_PKT_BYTES;
                uint8_t rx_pkt[SC_MAX_PKT_BYTES];
                for (size_t i = 0; i < nbytes; ++i) {
                    rx_pkt[i] = (uint8_t)((dec->nibbles[2 * i] << 4) | (dec->nibbles[2 * i + 1] & 0x0FU));
                }

                sc_rx_status_t st = sc_decode_packet(
                    rx_pkt, nbytes, passphrase,
                    m->last_text, &m->rx_img, &m->rx_img_id, &m->rx_img_chunk_mask
                );
                m->status = st;
                m->last_rx_band = band;
                if (st == SC_RX_TEXT_OK) {
                    ++m->text_rx_count;
                } else if (st == SC_RX_IMG_OK) {
                    ++m->img_rx_count;
                }
            }
            dec->state = 0;
            dec->committed_sym = -1;
        } else if (dec->state == 2 && dec->nibble_count < (SC_MAX_PKT_BYTES * 2U)) {
            int nib = (best_sym == SC_SYM_REPEAT) ? dec->prev_nibble : best_sym;
            if (nib >= 0 && nib < 16) {
                dec->nibbles[dec->nibble_count++] = (uint8_t)nib;
                dec->prev_nibble = nib;
                m->status = SC_RX_SYNCING;
                m->rx_nibbles = (uint8_t)dec->nibble_count;
            }
        }
    }

    m->peak_snr = best_snr_all;
    m->peak_freq_hz = (best_snr_all >= 2.6f) ? peak_hz : 0U;
}

static inline void sc_rx_modem_feed_i16(
    sc_rx_modem_t *m, const int16_t *samples, size_t count, const char *passphrase
)
{
    if (!m || !samples) return;
    float hop_buf[256];
    for (size_t i = 0; i < count; ++i) {
        /* Temporarily stage into ring tail scratch via hop accumulator */
        m->fft_im[m->ring_fill++] = (float)samples[i] / 32768.0f;
        if (m->ring_fill >= m->hop_size) {
            memcpy(hop_buf, m->fft_im, m->hop_size * sizeof(float));
            m->ring_fill = 0;
            sc_rx_process_hop(m, hop_buf, passphrase);
        }
    }
}

/* ============================================================================
 * 4. 24x24 4-Color Image Helpers (Presets, Pixel Access, Quantizer, WAV/BMP)
 * ============================================================================ */

static inline uint16_t sc_rgb565(uint8_t r, uint8_t g, uint8_t b)
{
    return (uint16_t)(((uint16_t)(r & 0xF8U) << 8) | ((uint16_t)(g & 0xFCU) << 3) | (b >> 3));
}

static inline void sc_rgb565_to_rgb888(uint16_t c, uint8_t *r, uint8_t *g, uint8_t *b)
{
    *r = (uint8_t)(((c >> 11) & 0x1FU) * 255U / 31U);
    *g = (uint8_t)(((c >> 5) & 0x3FU) * 255U / 63U);
    *b = (uint8_t)((c & 0x1FU) * 255U / 31U);
}

static inline uint8_t sc_image24_get_px(const sc_image24_t *img, int x, int y)
{
    if (!img || x < 0 || x >= SC_IMG_W || y < 0 || y >= SC_IMG_H) return 0;
    int idx = y * SC_IMG_ROW_BYTES + (x >> 2);
    int shift = (3 - (x & 3)) * 2;
    return (uint8_t)((img->pixels[idx] >> shift) & 0x03U);
}

static inline void sc_image24_set_px(sc_image24_t *img, int x, int y, uint8_t color_idx)
{
    if (!img || x < 0 || x >= SC_IMG_W || y < 0 || y >= SC_IMG_H) return;
    int idx = y * SC_IMG_ROW_BYTES + (x >> 2);
    int shift = (3 - (x & 3)) * 2;
    img->pixels[idx] = (uint8_t)((img->pixels[idx] & ~(0x03U << shift)) | ((color_idx & 0x03U) << shift));
}

static inline void sc_image24_load_preset(sc_image24_t *img, int preset_idx)
{
    if (!img) return;
    memset(img, 0, sizeof(*img));
    int p = preset_idx & 3;

    if (p == 0) {
        /* Preset 0: Cyber Padlock & Sine Wave */
        img->palette[1] = sc_rgb565(0, 229, 255);
        img->palette[2] = sc_rgb565(245, 165, 16);
        img->palette[3] = sc_rgb565(245, 252, 255);
        for (int x = 0; x < 24; ++x) {
            int sy = 12 + (int)(4.5f * sinf((float)x * 0.62f));
            sc_image24_set_px(img, x, sy, 1);
            if (sy + 1 < 24) sc_image24_set_px(img, x, sy + 1, 1);
        }
        for (int a = 0; a <= 180; a += 12) {
            float rad = (float)a * 3.14159265f / 180.0f;
            int sx = 12 + (int)roundf(4.5f * cosf(rad));
            int sy = 9 - (int)roundf(4.5f * sinf(rad));
            sc_image24_set_px(img, sx, sy, 3);
        }
        for (int y = 9; y <= 19; ++y) {
            for (int x = 6; x <= 18; ++x) {
                bool edge = (x == 6 || x == 18 || y == 9 || y == 19);
                sc_image24_set_px(img, x, y, edge ? 3 : 2);
            }
        }
        sc_image24_set_px(img, 12, 13, 0);
        sc_image24_set_px(img, 12, 14, 0);
        sc_image24_set_px(img, 12, 15, 0);
    } else if (p == 1) {
        /* Preset 1: Tactical Sonar Radar Scope */
        img->palette[1] = sc_rgb565(16, 125, 110);
        img->palette[2] = sc_rgb565(34, 235, 135);
        img->palette[3] = sc_rgb565(255, 255, 255);
        for (int y = 0; y < 24; ++y) {
            for (int x = 0; x < 24; ++x) {
                float d = hypotf((float)x - 11.5f, (float)y - 11.5f);
                if (fabsf(d - 10.5f) < 0.75f || fabsf(d - 5.5f) < 0.65f) {
                    sc_image24_set_px(img, x, y, 1);
                } else if ((x == 12 || y == 12) && d < 10.5f) {
                    sc_image24_set_px(img, x, y, 1);
                }
            }
        }
        for (int r = 0; r < 10; ++r) {
            sc_image24_set_px(img, 12 + (r * 7) / 10, 12 - (r * 7) / 10, 2);
        }
        sc_image24_set_px(img, 16, 7, 3);
        sc_image24_set_px(img, 17, 7, 2);
        sc_image24_set_px(img, 16, 8, 2);
        sc_image24_set_px(img, 7, 15, 3);
    } else if (p == 2) {
        /* Preset 2: AI Vision Eye Iris */
        img->palette[1] = sc_rgb565(145, 70, 255);
        img->palette[2] = sc_rgb565(0, 225, 255);
        img->palette[3] = sc_rgb565(255, 255, 255);
        for (int y = 0; y < 24; ++y) {
            for (int x = 0; x < 24; ++x) {
                float nx = ((float)x - 11.5f) / 10.5f;
                float ny = ((float)y - 11.5f) / 6.2f;
                float e = nx * nx + ny * ny;
                float d = hypotf((float)x - 11.5f, (float)y - 11.5f);
                if (fabsf(e - 1.0f) < 0.22f) sc_image24_set_px(img, x, y, 1);
                else if (d < 4.6f && d >= 2.1f) sc_image24_set_px(img, x, y, 2);
                else if (d < 2.1f) sc_image24_set_px(img, x, y, 3);
            }
        }
        sc_image24_set_px(img, 10, 10, 3);
    } else {
        /* Preset 3: Pixel Beacon Heart / Smile */
        img->palette[1] = sc_rgb565(239, 68, 68);
        img->palette[2] = sc_rgb565(251, 191, 36);
        img->palette[3] = sc_rgb565(255, 255, 255);
        for (int y = 2; y < 22; ++y) {
            for (int x = 2; x < 22; ++x) {
                float fx = ((float)x - 11.5f) / 7.5f;
                float fy = (11.0f - (float)y) / 7.5f;
                float eq = powf(fx * fx + fy * fy - 0.35f, 3.0f) - fx * fx * fy * fy * fy;
                if (eq <= 0.0f) {
                    sc_image24_set_px(img, x, y, (fx < -0.15f && fy > 0.15f) ? 3 : 1);
                }
            }
        }
        for (int i = 0; i < 4; ++i) {
            sc_image24_set_px(img, 2 + i, 2, 2);
            sc_image24_set_px(img, 2, 2 + i, 2);
            sc_image24_set_px(img, 21 - i, 21, 2);
            sc_image24_set_px(img, 21, 21 - i, 2);
        }
    }
}

/* Convert any W x H RGB565 image (camera frame or decoded photo) into a dithered 4-color 24x24 image */
static inline void sc_image24_from_rgb565(
    sc_image24_t *out, const uint16_t *src, int src_w, int src_h, bool byte_swapped
)
{
    if (!out || !src || src_w <= 0 || src_h <= 0) return;
    memset(out, 0, sizeof(*out));

    int side = (src_w < src_h) ? src_w : src_h;
    int ox = (src_w - side) / 2;
    int oy = (src_h - side) / 2;

    float r_img[SC_IMG_H][SC_IMG_W];
    float g_img[SC_IMG_H][SC_IMG_W];
    float b_img[SC_IMG_H][SC_IMG_W];

    /* Accumulate 3 luminance-bucketed color centroids above black threshold */
    float sum_r[3] = {0}, sum_g[3] = {0}, sum_b[3] = {0};
    int cnt[3] = {0};

    for (int y = 0; y < SC_IMG_H; ++y) {
        int sy0 = oy + (y * side) / SC_IMG_H;
        int sy1 = oy + ((y + 1) * side) / SC_IMG_H;
        if (sy1 <= sy0) sy1 = sy0 + 1;
        for (int x = 0; x < SC_IMG_W; ++x) {
            int sx0 = ox + (x * side) / SC_IMG_W;
            int sx1 = ox + ((x + 1) * side) / SC_IMG_W;
            if (sx1 <= sx0) sx1 = sx0 + 1;

            int ar = 0, ag = 0, ab = 0, n = 0;
            for (int sy = sy0; sy < sy1 && sy < src_h; sy += 2) {
                for (int sx = sx0; sx < sx1 && sx < src_w; sx += 2) {
                    uint16_t px = src[sy * src_w + sx];
                    if (byte_swapped) px = (uint16_t)((px >> 8) | (px << 8));
                    uint8_t r8, g8, b8;
                    sc_rgb565_to_rgb888(px, &r8, &g8, &b8);
                    ar += r8; ag += g8; ab += b8; ++n;
                }
            }
            if (n == 0) n = 1;
            float rf = (float)ar / (float)n;
            float gf = (float)ag / (float)n;
            float bf = (float)ab / (float)n;
            r_img[y][x] = rf; g_img[y][x] = gf; b_img[y][x] = bf;

            float lum = 0.299f * rf + 0.587f * gf + 0.114f * bf;
            if (lum >= 36.0f) {
                int bucket = (lum < 110.0f) ? 0 : ((lum < 185.0f) ? 1 : 2);
                sum_r[bucket] += rf; sum_g[bucket] += gf; sum_b[bucket] += bf;
                ++cnt[bucket];
            }
        }
    }

    uint8_t pal_rgb[4][3] = { {0, 0, 0}, {0, 190, 220}, {240, 175, 40}, {248, 250, 252} };
    out->palette[0] = 0x0000U;
    for (int k = 0; k < 3; ++k) {
        if (cnt[k] > 0) {
            pal_rgb[k + 1][0] = (uint8_t)(sum_r[k] / (float)cnt[k]);
            pal_rgb[k + 1][1] = (uint8_t)(sum_g[k] / (float)cnt[k]);
            pal_rgb[k + 1][2] = (uint8_t)(sum_b[k] / (float)cnt[k]);
        }
        out->palette[k + 1] = sc_rgb565(pal_rgb[k + 1][0], pal_rgb[k + 1][1], pal_rgb[k + 1][2]);
    }

    /* Floyd-Steinberg error-diffusion dithering into the 4-color palette */
    for (int y = 0; y < SC_IMG_H; ++y) {
        for (int x = 0; x < SC_IMG_W; ++x) {
            float cr = (r_img[y][x] < 0.0f) ? 0.0f : ((r_img[y][x] > 255.0f) ? 255.0f : r_img[y][x]);
            float cg = (g_img[y][x] < 0.0f) ? 0.0f : ((g_img[y][x] > 255.0f) ? 255.0f : g_img[y][x]);
            float cb = (b_img[y][x] < 0.0f) ? 0.0f : ((b_img[y][x] > 255.0f) ? 255.0f : b_img[y][x]);

            int best_c = 0;
            float best_d = 1e12f;
            for (int c = 0; c < 4; ++c) {
                float dr = cr - (float)pal_rgb[c][0];
                float dg = cg - (float)pal_rgb[c][1];
                float db = cb - (float)pal_rgb[c][2];
                float d2 = 2.0f * dr * dr + 4.0f * dg * dg + 1.5f * db * db;
                if (d2 < best_d) { best_d = d2; best_c = c; }
            }
            sc_image24_set_px(out, x, y, (uint8_t)best_c);

            float er = (cr - (float)pal_rgb[best_c][0]) * 0.75f;
            float eg = (cg - (float)pal_rgb[best_c][1]) * 0.75f;
            float eb = (cb - (float)pal_rgb[best_c][2]) * 0.75f;

            if (x + 1 < SC_IMG_W) {
                r_img[y][x + 1] += er * (7.0f / 16.0f);
                g_img[y][x + 1] += eg * (7.0f / 16.0f);
                b_img[y][x + 1] += eb * (7.0f / 16.0f);
            }
            if (y + 1 < SC_IMG_H) {
                if (x > 0) {
                    r_img[y + 1][x - 1] += er * (3.0f / 16.0f);
                    g_img[y + 1][x - 1] += eg * (3.0f / 16.0f);
                    b_img[y + 1][x - 1] += eb * (3.0f / 16.0f);
                }
                r_img[y + 1][x] += er * (5.0f / 16.0f);
                g_img[y + 1][x] += eg * (5.0f / 16.0f);
                b_img[y + 1][x] += eb * (5.0f / 16.0f);
                if (x + 1 < SC_IMG_W) {
                    r_img[y + 1][x + 1] += er * (1.0f / 16.0f);
                    g_img[y + 1][x + 1] += eg * (1.0f / 16.0f);
                    b_img[y + 1][x + 1] += eb * (1.0f / 16.0f);
                }
            }
        }
    }
}

/* Render a 24x24 image scaled by `scale` into an RGB565 buffer (with optional scanline mask) */
static inline void sc_image24_blit_rgb565(
    const sc_image24_t *img, uint8_t chunk_mask,
    uint16_t *dst, int dst_stride, int dst_x, int dst_y, int scale
)
{
    if (!img || !dst || scale <= 0) return;
    for (int y = 0; y < SC_IMG_H; ++y) {
        int chunk = y / SC_IMG_ROWS_PER_CHUNK;
        bool valid = ((chunk_mask >> chunk) & 1U) != 0U;
        for (int x = 0; x < SC_IMG_W; ++x) {
            uint16_t col;
            if (valid) {
                uint8_t ci = sc_image24_get_px(img, x, y);
                col = img->palette[ci & 3U];
            } else {
                col = ((x + y) & 1) ? sc_rgb565(18, 28, 42) : sc_rgb565(8, 12, 20);
            }
            for (int dy = 0; dy < scale; ++dy) {
                uint16_t *row = dst + (dst_y + y * scale + dy) * dst_stride + (dst_x + x * scale);
                for (int dx = 0; dx < scale; ++dx) {
                    row[dx] = col;
                }
            }
        }
    }
}

#ifndef SC_NO_STDIO
static inline bool sc_save_wav_mono16(const char *path, const int16_t *pcm, size_t samples, uint32_t sample_rate)
{
    if (!path || !pcm || samples == 0) return false;
    FILE *fp = fopen(path, "wb");
    if (!fp) return false;
    uint32_t data_sz = (uint32_t)(samples * 2U);
    uint32_t riff_sz = 36U + data_sz;
    uint32_t br = sample_rate * 2U;
    uint8_t hdr[44] = {
        'R','I','F','F',
        (uint8_t)riff_sz, (uint8_t)(riff_sz >> 8), (uint8_t)(riff_sz >> 16), (uint8_t)(riff_sz >> 24),
        'W','A','V','E','f','m','t',' ',
        16,0,0,0, 1,0, 1,0,
        (uint8_t)sample_rate, (uint8_t)(sample_rate >> 8), (uint8_t)(sample_rate >> 16), (uint8_t)(sample_rate >> 24),
        (uint8_t)br, (uint8_t)(br >> 8), (uint8_t)(br >> 16), (uint8_t)(br >> 24),
        2,0, 16,0,
        'd','a','t','a',
        (uint8_t)data_sz, (uint8_t)(data_sz >> 8), (uint8_t)(data_sz >> 16), (uint8_t)(data_sz >> 24)
    };
    bool ok = (fwrite(hdr, 1, 44, fp) == 44) && (fwrite(pcm, 2, samples, fp) == samples);
    fclose(fp);
    return ok;
}

static inline size_t sc_load_wav_mono16(
    const char *path, int16_t *out_pcm, size_t max_samples, uint32_t *out_sample_rate
)
{
    if (!path || !out_pcm || max_samples == 0) return 0;
    FILE *fp = fopen(path, "rb");
    if (!fp) return 0;
    uint8_t hdr[44];
    if (fread(hdr, 1, 44, fp) != 44 || memcmp(hdr, "RIFF", 4) != 0 || memcmp(hdr + 8, "WAVE", 4) != 0) {
        fclose(fp);
        return 0;
    }
    uint16_t ch = (uint16_t)hdr[22] | ((uint16_t)hdr[23] << 8);
    uint32_t sr = (uint32_t)hdr[24] | ((uint32_t)hdr[25] << 8) | ((uint32_t)hdr[26] << 16) | ((uint32_t)hdr[27] << 24);
    uint16_t bits = (uint16_t)hdr[34] | ((uint16_t)hdr[35] << 8);
    uint32_t dsz = (uint32_t)hdr[40] | ((uint32_t)hdr[41] << 8) | ((uint32_t)hdr[42] << 16) | ((uint32_t)hdr[43] << 24);
    if (bits != 16U || (ch != 1U && ch != 2U) || sr < 8000U || sr > 96000U) {
        fclose(fp);
        return 0;
    }
    if (out_sample_rate) *out_sample_rate = sr;
    size_t frames = dsz / (2U * ch);
    if (frames > max_samples) frames = max_samples;
    size_t got = 0;
    if (ch == 1U) {
        got = fread(out_pcm, 2, frames, fp);
    } else {
        int16_t pair[2];
        while (got < frames && fread(pair, 2, 2, fp) == 2) {
            out_pcm[got++] = (int16_t)(((int32_t)pair[0] + (int32_t)pair[1]) / 2);
        }
    }
    fclose(fp);
    return got;
}

/* Save retrieved 24x24 image upscaled 4x as a standard 96x96 24-bit BMP */
static inline bool sc_image24_save_bmp96(const char *path, const sc_image24_t *img)
{
    if (!path || !img) return false;
    FILE *fp = fopen(path, "wb");
    if (!fp) return false;
    const int W = 96, H = 96;
    const uint32_t img_bytes = (uint32_t)(W * H * 3);
    const uint32_t file_sz = 54U + img_bytes;
    uint8_t hdr[54];
    memset(hdr, 0, sizeof(hdr));
    hdr[0] = 'B'; hdr[1] = 'M';
    hdr[2] = (uint8_t)file_sz; hdr[3] = (uint8_t)(file_sz >> 8);
    hdr[4] = (uint8_t)(file_sz >> 16); hdr[5] = (uint8_t)(file_sz >> 24);
    hdr[10] = 54; hdr[14] = 40;
    hdr[18] = (uint8_t)W; hdr[22] = (uint8_t)H;
    hdr[26] = 1; hdr[28] = 24;
    if (fwrite(hdr, 1, 54, fp) != 54) { fclose(fp); return false; }

    uint8_t row[96 * 3];
    for (int y = H - 1; y >= 0; --y) {
        int sy = y / 4;
        for (int x = 0; x < W; ++x) {
            uint8_t ci = sc_image24_get_px(img, x / 4, sy);
            uint8_t r8, g8, b8;
            sc_rgb565_to_rgb888(img->palette[ci & 3U], &r8, &g8, &b8);
            row[x * 3 + 0] = b8;
            row[x * 3 + 1] = g8;
            row[x * 3 + 2] = r8;
        }
        if (fwrite(row, 1, sizeof(row), fp) != sizeof(row)) { fclose(fp); return false; }
    }
    fclose(fp);
    return true;
}
#endif /* SC_NO_STDIO */

#ifdef __cplusplus
}
#endif
