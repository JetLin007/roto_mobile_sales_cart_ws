#include "driver_bms/core/pylon_codec.hpp"

#include <array>
#include <cctype>
#include <cstdio>

namespace driver_bms {
namespace pylon {

// ----------------------------------------------------------------------------
// HEX-ASCII
// ----------------------------------------------------------------------------
namespace {

int hex_nibble(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  throw PylonError(std::string("invalid hex character: '") + c + "'");
}

char hex_upper(uint8_t nibble) {
  static const char * kDigits = "0123456789ABCDEF";
  return kDigits[nibble & 0x0F];
}

}  // namespace

std::string hex_encode(const uint8_t * data, std::size_t len) {
  std::string out;
  out.reserve(len * 2);
  for (std::size_t i = 0; i < len; ++i) {
    out.push_back(hex_upper(data[i] >> 4));
    out.push_back(hex_upper(data[i] & 0x0F));
  }
  return out;
}

std::string hex_encode(const Bytes & data) {
  return hex_encode(data.data(), data.size());
}

Bytes hex_decode(const std::string & ascii) {
  if (ascii.size() % 2 != 0) {
    throw PylonError("hex decode: odd length " + std::to_string(ascii.size()));
  }
  Bytes out;
  out.reserve(ascii.size() / 2);
  for (std::size_t i = 0; i < ascii.size(); i += 2) {
    int hi = hex_nibble(ascii[i]);
    int lo = hex_nibble(ascii[i + 1]);
    out.push_back(static_cast<uint8_t>((hi << 4) | lo));
  }
  return out;
}

Bytes hex_decode(const Bytes & ascii) {
  std::string s(ascii.begin(), ascii.end());
  return hex_decode(s);
}

// ----------------------------------------------------------------------------
// LCHKSUM / LENGTH
// ----------------------------------------------------------------------------
uint8_t lchksum(uint16_t lenid) {
  const uint8_t n0 = static_cast<uint8_t>((lenid >> 8) & 0x0F);
  const uint8_t n1 = static_cast<uint8_t>((lenid >> 4) & 0x0F);
  const uint8_t n2 = static_cast<uint8_t>(lenid & 0x0F);
  const uint8_t sum = static_cast<uint8_t>((n0 + n1 + n2) & 0x0F);
  // 取反加 1，保留低 4bit（Python: (~checksum + 1) & 0xF）
  return static_cast<uint8_t>((~sum + 1) & 0x0F);
}

uint16_t make_length(uint16_t lenid) {
  return static_cast<uint16_t>((static_cast<uint16_t>(lchksum(lenid)) << 12) |
                               (lenid & 0x0FFF));
}

bool verify_length(uint16_t length) {
  const uint8_t field = static_cast<uint8_t>((length >> 12) & 0x0F);
  const uint16_t lenid = length & 0x0FFF;
  return field == lchksum(lenid);
}

// ----------------------------------------------------------------------------
// CHKSUM
// ----------------------------------------------------------------------------
uint16_t checksum_neg_mod65536(const Bytes & data) {
  uint32_t sum = 0;
  for (uint8_t b : data) sum += b;
  const uint16_t low = static_cast<uint16_t>(sum & 0xFFFFu);
  // Python: (~checksum + 1) & 0xFFFF
  return static_cast<uint16_t>((~low + 1u) & 0xFFFFu);
}

uint16_t frame_checksum(const Bytes & frame) {
  if (frame.size() < 6) {
    throw PylonError("frame_checksum: frame too short " +
                     std::to_string(frame.size()));
  }
  // 累加 VER..INFO，即 raw[1 : size-5]
  Bytes mid(frame.begin() + 1, frame.end() - 5);
  return checksum_neg_mod65536(mid);
}

// ----------------------------------------------------------------------------
// build / parse
// ----------------------------------------------------------------------------
Bytes build_frame(uint8_t ver, uint8_t adr, uint8_t cid1, uint8_t cid2,
                  const Bytes & info) {
  // LENID 口径：INFO 在线路上是 HEX-ASCII，故 LENID = ASCII 字符数 = 字节数*2
  const uint16_t lenid = static_cast<uint16_t>(info.size() * 2);
  if (lenid > 0x0FFF) {
    throw PylonError("build_frame: INFO too long for 12bit LENID");
  }
  const uint16_t length = make_length(lenid);

  char head[16];
  std::snprintf(head, sizeof(head), "%02X%02X%02X%02X%04X",
                ver, adr, cid1, cid2, length);

  Bytes frame;
  frame.reserve(1 + 12 + info.size() * 2 + 4 + 1);
  frame.push_back(kSoi);
  frame.insert(frame.end(), head, head + 12);  // VER ADR CID1 CID2 LENGTH
  const std::string info_hex = hex_encode(info);
  frame.insert(frame.end(), info_hex.begin(), info_hex.end());

  // CHKSUM 覆盖 VER..INFO（当前 frame 去掉 SOI 的全部字节）
  const Bytes mid(frame.begin() + 1, frame.end());
  const uint16_t chk = checksum_neg_mod65536(mid);
  char chk_hex[5];
  std::snprintf(chk_hex, sizeof(chk_hex), "%04X", chk);
  frame.insert(frame.end(), chk_hex, chk_hex + 4);
  frame.push_back(kEoi);
  return frame;
}

ParsedFrame parse_frame(const Bytes & raw) {
  // 最小无 INFO 帧：SOI + VER/ADR/CID/LENGTH(12) + CHKSUM(4) + EOI = 18
  if (raw.size() < 18) {
    throw PylonError("parse_frame: raw too short (" + std::to_string(raw.size()) + ")");
  }
  if (raw.front() != kSoi) {
    throw PylonError("parse_frame: missing SOI 0x3E");
  }
  if (raw.back() != kEoi) {
    throw PylonError("parse_frame: missing EOI 0x0D");
  }

  ParsedFrame f;
  f.raw = raw;

  auto field_u8 = [&](std::size_t off) -> uint8_t {
    Bytes pair(raw.begin() + off, raw.begin() + off + 2);
    Bytes decoded = hex_decode(pair);
    return decoded.at(0);
  };

  f.ver = field_u8(1);
  f.adr = field_u8(3);
  f.cid1 = field_u8(5);
  f.cid2 = field_u8(7);

  Bytes len_bytes(raw.begin() + 9, raw.begin() + 13);
  Bytes len_decoded = hex_decode(len_bytes);  // 4 HEX → 2 字节
  f.length = static_cast<uint16_t>((len_decoded[0] << 8) | len_decoded[1]);
  f.lchksum_ok = verify_length(f.length);

  const uint16_t lenid = f.length & 0x0FFF;
  const std::size_t info_start = 13;
  const std::size_t info_ascii_len = lenid;
  if (info_start + info_ascii_len + 5 > raw.size()) {
    throw PylonError("parse_frame: LENID exceeds frame buffer");
  }

  f.info_ascii.assign(raw.begin() + info_start,
                      raw.begin() + info_start + info_ascii_len);
  const std::size_t chk_start = info_start + info_ascii_len;

  Bytes chk_bytes(raw.begin() + chk_start, raw.begin() + chk_start + 4);
  Bytes chk_decoded = hex_decode(chk_bytes);
  const uint16_t chk_in_frame =
      static_cast<uint16_t>((chk_decoded[0] << 8) | chk_decoded[1]);
  const uint16_t chk_calc = frame_checksum(raw);
  f.chksum_ok = (chk_in_frame == chk_calc);

  try {
    f.info_raw = hex_decode(f.info_ascii);
  } catch (const PylonError &) {
    f.info_raw.clear();
  }
  return f;
}

const char * rtn_description(uint8_t rtn) {
  switch (rtn) {
    case kRtnOk: return "OK";
    case kRtnVerErr: return "VER error";
    case kRtnChksumErr: return "CHKSUM error";
    case kRtnLchksumErr: return "LCHKSUM error";
    case kRtnCid2Invalid: return "CID2 invalid";
    case kRtnCmdFormatErr: return "command format error";
    case kRtnInfoInvalid: return "INFO data invalid";
    case kRtnAdrErr: return "ADR error";
    case kRtnCommErr: return "internal communication error";
    default: return "unknown RTN";
  }
}

}  // namespace pylon
}  // namespace driver_bms
