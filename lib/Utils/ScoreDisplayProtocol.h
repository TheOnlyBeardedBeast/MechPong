#pragma once

// Shared protocol for the MechPong Alfa-Zeta / Flipdigits magnetic 7-segment
// score displays.
//
// The displays share Serial1 with the WAV Trigger (57600 baud). Each display
// has a configurable identification number (address 0x00..0xFE; 0xFF is the
// broadcast address). A digit update frame is:
//
//     0x80 | 0x89 | <address> | <seven-segment mask> | 0x8F
//
//   0x80  frame start
//   0x89  display data immediately and refresh
//   data  bits 0..6 drive the seven segments (bit 7 ignored)
//   0x8F  frame end
//
// The WAV Trigger on the same bus ignores these frames: its parser looks for
// 0xF0 0xAA, while these frames start with 0x80 and the segment masks never
// equal 0xAA.

#define SCORE_DISPLAY_DIGIT_COUNT 4

#define SCORE_DISPLAY_HEADER 0x80
#define SCORE_DISPLAY_CMD_SHOW 0x89
#define SCORE_DISPLAY_CMD_SHOW_DELAYED 0x8A
#define SCORE_DISPLAY_END 0x8F

#define SCORE_DISPLAY_BROADCAST_ADDRESS 0xFF
#define SCORE_DISPLAY_MIN_ID 0x00
#define SCORE_DISPLAY_MAX_ID 0xFE

// Seven-segment masks (bits 0..6), matching the Alfa-Zeta module layout.
#define SCORE_DISPLAY_DIGIT_0 0x3F
#define SCORE_DISPLAY_DIGIT_1 0x06
#define SCORE_DISPLAY_DIGIT_2 0x5B
#define SCORE_DISPLAY_DIGIT_3 0x4F
#define SCORE_DISPLAY_DIGIT_4 0x66
#define SCORE_DISPLAY_DIGIT_5 0x6D
#define SCORE_DISPLAY_DIGIT_6 0x7D
#define SCORE_DISPLAY_DIGIT_7 0x07
#define SCORE_DISPLAY_DIGIT_8 0x7F
#define SCORE_DISPLAY_DIGIT_9 0x6F

// Letter masks for text status messages (bits 0..6 = segments a..g).
// Mixed upper/lowercase shapes are chosen where a capital glyph would be
// ambiguous or identical to another letter: for example A is rendered as the
// capital shape and R as the lowercase "r" shape, b/d/n/q/r/t/v/y use their
// readable lowercase forms.
#define SCORE_DISPLAY_LETTER_A 0x77 // A: a b c e f g
#define SCORE_DISPLAY_LETTER_B 0x7C // b: c d e f g
#define SCORE_DISPLAY_LETTER_C 0x39 // C: a d e f
#define SCORE_DISPLAY_LETTER_D 0x5E // d: b c d e g
#define SCORE_DISPLAY_LETTER_E 0x79 // E: a d e f g
#define SCORE_DISPLAY_LETTER_F 0x71 // F: a e f g
#define SCORE_DISPLAY_LETTER_G 0x3D // G: a c d e f
#define SCORE_DISPLAY_LETTER_H 0x76 // H: b c e f g
#define SCORE_DISPLAY_LETTER_I 0x06 // I: b c
#define SCORE_DISPLAY_LETTER_J 0x1E // J: b c d e
#define SCORE_DISPLAY_LETTER_K 0x7A // k: b d e f g
#define SCORE_DISPLAY_LETTER_L 0x38 // L: d e f
#define SCORE_DISPLAY_LETTER_M 0x37 // M: a b c e f
#define SCORE_DISPLAY_LETTER_N 0x54 // n: c e g
#define SCORE_DISPLAY_LETTER_O 0x3F // O: a b c d e f
#define SCORE_DISPLAY_LETTER_P 0x73 // P: a b e f g
#define SCORE_DISPLAY_LETTER_Q 0x67 // q: a b c f g
#define SCORE_DISPLAY_LETTER_R 0x50 // r: e g
#define SCORE_DISPLAY_LETTER_S 0x6D // S: a c d f g
#define SCORE_DISPLAY_LETTER_T 0x78 // t: d e f g
#define SCORE_DISPLAY_LETTER_U 0x3E // U: b c d e f
#define SCORE_DISPLAY_LETTER_V 0x1C // v: c d e
#define SCORE_DISPLAY_LETTER_W 0x2A // W: b d f
#define SCORE_DISPLAY_LETTER_X 0x36 // X: b c e f
#define SCORE_DISPLAY_LETTER_Y 0x6E // y: b c d f g
#define SCORE_DISPLAY_LETTER_Z 0x5B // Z: a b d e g

#define SCORE_DISPLAY_BLANK 0x00
#define SCORE_DISPLAY_DASH 0x40 // -

// Lookup a seven-segment mask for an ASCII digit or letter (case-insensitive;
// each letter uses the readable mixed-case glyph above). Unknown characters
// and spaces return a blank mask.
static inline uint8_t scoreDisplayCharMask(char c)
{
    if (c >= 'a' && c <= 'z')
    {
        c = (char)(c - 'a' + 'A');
    }

    switch (c)
    {
    case '0': return SCORE_DISPLAY_DIGIT_0;
    case '1': return SCORE_DISPLAY_DIGIT_1;
    case '2': return SCORE_DISPLAY_DIGIT_2;
    case '3': return SCORE_DISPLAY_DIGIT_3;
    case '4': return SCORE_DISPLAY_DIGIT_4;
    case '5': return SCORE_DISPLAY_DIGIT_5;
    case '6': return SCORE_DISPLAY_DIGIT_6;
    case '7': return SCORE_DISPLAY_DIGIT_7;
    case '8': return SCORE_DISPLAY_DIGIT_8;
    case '9': return SCORE_DISPLAY_DIGIT_9;
    case 'A': return SCORE_DISPLAY_LETTER_A;
    case 'B': return SCORE_DISPLAY_LETTER_B;
    case 'C': return SCORE_DISPLAY_LETTER_C;
    case 'D': return SCORE_DISPLAY_LETTER_D;
    case 'E': return SCORE_DISPLAY_LETTER_E;
    case 'F': return SCORE_DISPLAY_LETTER_F;
    case 'G': return SCORE_DISPLAY_LETTER_G;
    case 'H': return SCORE_DISPLAY_LETTER_H;
    case 'I': return SCORE_DISPLAY_LETTER_I;
    case 'J': return SCORE_DISPLAY_LETTER_J;
    case 'K': return SCORE_DISPLAY_LETTER_K;
    case 'L': return SCORE_DISPLAY_LETTER_L;
    case 'M': return SCORE_DISPLAY_LETTER_M;
    case 'N': return SCORE_DISPLAY_LETTER_N;
    case 'O': return SCORE_DISPLAY_LETTER_O;
    case 'P': return SCORE_DISPLAY_LETTER_P;
    case 'Q': return SCORE_DISPLAY_LETTER_Q;
    case 'R': return SCORE_DISPLAY_LETTER_R;
    case 'S': return SCORE_DISPLAY_LETTER_S;
    case 'T': return SCORE_DISPLAY_LETTER_T;
    case 'U': return SCORE_DISPLAY_LETTER_U;
    case 'V': return SCORE_DISPLAY_LETTER_V;
    case 'W': return SCORE_DISPLAY_LETTER_W;
    case 'X': return SCORE_DISPLAY_LETTER_X;
    case 'Y': return SCORE_DISPLAY_LETTER_Y;
    case 'Z': return SCORE_DISPLAY_LETTER_Z;
    case '-': return SCORE_DISPLAY_DASH;
    default: return SCORE_DISPLAY_BLANK;
    }
}

// Default module addresses for the four digits: Player 1 tens, Player 1 ones,
// Player 2 tens, Player 2 ones. The ones-digit addresses preserve the old
// two-display assignment (Player 1 = 0xF1, Player 2 = 0xF0).
#define SCORE_DISPLAY_DEFAULT_ID_P1_TENS 0xF3
#define SCORE_DISPLAY_DEFAULT_ID_P1_ONES 0xF1
#define SCORE_DISPLAY_DEFAULT_ID_P2_TENS 0xF2
#define SCORE_DISPLAY_DEFAULT_ID_P2_ONES 0xF0
