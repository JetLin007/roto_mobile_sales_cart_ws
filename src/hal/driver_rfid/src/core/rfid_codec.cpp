// =============================================================================
// rfid_codec.cpp — EPCList 解析 / 集合 diff / 核验判定的纯逻辑实现
// =============================================================================
#include "driver_rfid/core/rfid_types.hpp"

#include <algorithm>
#include <cctype>
#include <set>
#include <unordered_set>

namespace driver_rfid::core {

std::string normalize_epc(std::string raw) {
  std::string out;
  out.reserve(raw.size());
  for (char ch : raw) {
    const unsigned char uc = static_cast<unsigned char>(ch);
    if (std::isspace(uc) || ch == ':' || ch == '-') continue;
    out.push_back(static_cast<char>(std::toupper(uc)));
  }
  // 去掉常见 0X 前缀（去分隔符后形如 "0XE200..."）
  if (out.size() >= 2 && out[0] == '0' && (out[1] == 'X')) {
    out.erase(0, 2);
  }
  return out;
}

std::string bytes_to_hex_upper(const unsigned char * data, int len) {
  static const char kHex[] = "0123456789ABCDEF";
  if (data == nullptr || len <= 0) return {};
  std::string s(static_cast<size_t>(len) * 2, '0');
  for (int i = 0; i < len; ++i) {
    s[2 * i] = kHex[(data[i] >> 4) & 0x0F];
    s[2 * i + 1] = kHex[data[i] & 0x0F];
  }
  return s;
}

std::vector<TagReading> parse_epc_list(const unsigned char * data, int total_len,
                                       int card_num) {
  std::vector<TagReading> tags;
  if (data == nullptr || total_len <= 0 || card_num <= 0) return tags;

  std::unordered_set<std::string> seen;
  seen.reserve(static_cast<size_t>(card_num) * 2);

  int pos = 0;
  for (int i = 0; i < card_num; ++i) {
    if (pos >= total_len) break;

    const unsigned char len_byte = data[pos++];
    // bit6=1：RSSI 后附加 7 字节相位/频点信息（手册 §3.3.8）
    const bool has_phase_ext = (len_byte & 0x40) != 0;
    // 长度在低 6 位；普通标签 EPC 长度（如 12=0x0C）bit6 为 0，&0x3F 不变
    int epc_len = len_byte & 0x3F;
    if (epc_len == 0) epc_len = len_byte;  // 兼容未按 bit6 编码的旧固件

    if (epc_len <= 0 || pos + epc_len + 1 > total_len) break;

    std::string epc = bytes_to_hex_upper(data + pos, epc_len);
    pos += epc_len;

    const int rssi = static_cast<int>(data[pos++]);

    if (has_phase_ext) {
      // 起始相位(2)+结束相位(2)+频点(3)，越界时直接结束（后续段已不可信）
      if (pos + 7 > total_len) break;
      pos += 7;
    }

    if (seen.insert(epc).second) {
      tags.push_back(TagReading{epc, rssi});
    }
  }
  return tags;
}

std::vector<std::string> to_epc_set(const std::vector<TagReading> & tags) {
  std::set<std::string> uniq;
  for (const auto & t : tags) {
    std::string epc = normalize_epc(t.epc);
    if (!epc.empty()) uniq.insert(std::move(epc));
  }
  return {uniq.begin(), uniq.end()};
}

std::vector<TagDiff> diff_sets(const std::vector<std::string> & baseline,
                               const std::vector<std::string> & current) {
  std::set<std::string> base, cur;
  for (const auto & e : baseline) {
    std::string n = normalize_epc(e);
    if (!n.empty()) base.insert(std::move(n));
  }
  for (const auto & e : current) {
    std::string n = normalize_epc(e);
    if (!n.empty()) cur.insert(std::move(n));
  }

  std::vector<TagDiff> out;
  for (const auto & epc : base) {
    if (cur.find(epc) == cur.end()) out.push_back(TagDiff{epc, DiffStatus::Taken});
  }
  for (const auto & epc : cur) {
    if (base.find(epc) == base.end()) out.push_back(TagDiff{epc, DiffStatus::Added});
  }
  std::sort(out.begin(), out.end(), [](const TagDiff & a, const TagDiff & b) {
    if (a.epc != b.epc) return a.epc < b.epc;
    return static_cast<int>(a.status) < static_cast<int>(b.status);
  });
  return out;
}

Verification judge_verification(const std::vector<std::string> & baseline,
                                const std::vector<std::string> & final_current,
                                const std::vector<std::string> & authorized) {
  std::set<std::string> base, cur, auth;
  for (const auto & e : baseline) base.insert(normalize_epc(e));
  for (const auto & e : final_current) cur.insert(normalize_epc(e));
  for (const auto & e : authorized) {
    std::string n = normalize_epc(e);
    if (!n.empty()) auth.insert(std::move(n));
  }
  base.erase("");
  cur.erase("");
  auth.erase("");

  // 云端未给授权清单：不做对错裁决，客观 diff 上报由云端/售后判定
  if (auth.empty()) return Verification::Match;

  std::set<std::string> taken;   // baseline - current
  std::set<std::string> added;   // current - baseline
  for (const auto & e : base) {
    if (!cur.count(e)) taken.insert(e);
  }
  for (const auto & e : cur) {
    if (!base.count(e)) added.insert(e);
  }

  // 任何未在开门前基线内的标签出现：混入/异常，不虚报成功
  if (!added.empty()) return Verification::Mismatch;

  // 授权且开门前确实在场的标签（基线漏读的授权标签不参与硬判定）
  std::set<std::string> expected_present;
  for (const auto & e : auth) {
    if (base.count(e)) expected_present.insert(e);
  }

  if (expected_present.empty()) {
    // 授权标签均未出现在基线：若还发生了取走动作，无法证明取的是授权商品
    return taken.empty() ? Verification::PartialMatch : Verification::Mismatch;
  }

  // 多拿：取走了非授权的基线标签
  for (const auto & e : taken) {
    if (!auth.count(e)) return Verification::Mismatch;
  }

  if (taken == expected_present) return Verification::Match;

  // 授权商品只取走一部分（少拿/放回）
  return Verification::PartialMatch;
}

const char * verification_name(Verification v) {
  switch (v) {
    case Verification::Match: return "MATCH";
    case Verification::PartialMatch: return "PARTIAL_MATCH";
    case Verification::Mismatch: return "MISMATCH";
  }
  return "UNKNOWN";
}

const char * sdk_error_text(int ret) {
  switch (ret) {
    case 0x00: return "OK";
    case 0x01: return "inventory ended before scantime with tags";
    case 0x02: return "inventory scantime elapsed with partial tags";
    case 0x05: return "access password error";
    case 0x0B: return "tag does not support command";
    case 0x18: return "module storage full";
    case 0x30: return "communication error";
    case 0x33: return "device busy executing another command";
    case 0x35: return "port already open";
    case 0x37: return "invalid frame handle";
    case 0xF8: return "antenna detection error (antenna disconnected?)";
    case 0xF9: return "command execution error";
    case 0xFA: return "tag present but communication unstable";
    case 0xFB: return "no tag available";
    case 0xFC: return "tag returned error code";
    case 0xFD: return "bad command length";
    case 0xFE: return "illegal command";
    case 0xFF: return "invalid parameter";
    default: return "unknown vendor code";
  }
}

int baud_to_code(int baud) {
  switch (baud) {
    case 9600: return 0;
    case 19200: return 1;
    case 38400: return 2;
    case 57600: return 5;
    case 115200: return 6;
    case 921600: return 7;
    default: return -1;
  }
}

bool transport_from_string(const std::string & raw, RfidTransport * out) {
  if (out == nullptr) return false;
  // 去首尾空白并转小写（ASCII，避免 locale 依赖）
  size_t begin = 0;
  while (begin < raw.size() &&
         std::isspace(static_cast<unsigned char>(raw[begin]))) {
    ++begin;
  }
  size_t end = raw.size();
  while (end > begin &&
         std::isspace(static_cast<unsigned char>(raw[end - 1]))) {
    --end;
  }
  std::string value;
  value.reserve(end - begin);
  for (size_t i = begin; i < end; ++i) {
    value.push_back(static_cast<char>(
        std::tolower(static_cast<unsigned char>(raw[i]))));
  }

  if (value == "auto") {
    *out = RfidTransport::Auto;
  } else if (value == "serial" || value == "uart" || value == "com") {
    *out = RfidTransport::Serial;
  } else if (value == "tcp" || value == "network" || value == "net" ||
             value == "eth" || value == "ethernet") {
    *out = RfidTransport::Tcp;
  } else {
    return false;
  }
  return true;
}

const char * transport_name(RfidTransport transport) {
  switch (transport) {
    case RfidTransport::Auto: return "auto";
    case RfidTransport::Serial: return "serial";
    case RfidTransport::Tcp: return "tcp";
  }
  return "unknown";
}

}  // namespace driver_rfid::core
