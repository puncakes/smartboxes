#include "util/mini_json.h"
#include <cctype>
#include <cstdio>
#include <cstdlib>

namespace mech {
namespace json {

namespace {

// Index just past the string literal starting at json[p] (which must be '"'),
// honouring backslash escapes. Returns npos if unterminated.
size_t skipString(const std::string& json, size_t p) {
    for (size_t i = p + 1; i < json.size(); ++i) {
        if (json[i] == '\\') {
            ++i;
            continue;
        }
        if (json[i] == '"') return i + 1;
    }
    return std::string::npos;
}

void appendUtf8(std::string& out, unsigned cp) {
    if (cp < 0x80)
        out += char(cp);
    else if (cp < 0x800) {
        out += char(0xC0 | (cp >> 6));
        out += char(0x80 | (cp & 0x3F));
    } else {
        out += char(0xE0 | (cp >> 12));
        out += char(0x80 | ((cp >> 6) & 0x3F));
        out += char(0x80 | (cp & 0x3F));
    }
}

// Decode the string literal starting at json[p] (a '"').
std::string readString(const std::string& json, size_t p) {
    std::string out;
    for (size_t i = p + 1; i < json.size(); ++i) {
        char c = json[i];
        if (c == '"') break;
        if (c != '\\' || i + 1 >= json.size()) {
            out += c;
            continue;
        }
        char e = json[++i];
        switch (e) {
            case 'n': out += '\n'; break;
            case 't': out += '\t'; break;
            case 'r': out += '\r'; break;
            case 'b': out += '\b'; break;
            case 'f': out += '\f'; break;
            case 'u':
                if (i + 4 < json.size()) {
                    try {
                        appendUtf8(out, (unsigned)std::stoul(json.substr(i + 1, 4), nullptr, 16));
                    } catch (...) {}
                    i += 4;
                }
                break;
            default: out += e; break;  // \" \\ \/
        }
    }
    return out;
}

// Position just past the ':' of the first "key": outside any string literal,
// so string values that happen to equal a key name are not matched.
size_t findKey(const std::string& json, const std::string& key) {
    size_t i = 0;
    while (i < json.size()) {
        if (json[i] != '"') {
            ++i;
            continue;
        }
        size_t end = skipString(json, i);
        if (end == std::string::npos) return std::string::npos;
        size_t colon = end;
        while (colon < json.size() && isspace((unsigned char)json[colon])) ++colon;
        if (colon < json.size() && json[colon] == ':' && readString(json, i) == key) return colon + 1;
        i = end;
    }
    return std::string::npos;
}

// Index of the bracket matching json[open] ('{' or '['), skipping strings.
size_t matchBracket(const std::string& json, size_t open) {
    const char o = json[open], c = (o == '{') ? '}' : ']';
    int depth = 0;
    for (size_t i = open; i < json.size(); ++i) {
        if (json[i] == '"') {
            i = skipString(json, i);
            if (i == std::string::npos) break;
            --i;
            continue;
        }
        if (json[i] == o)
            ++depth;
        else if (json[i] == c && --depth == 0)
            return i;
    }
    return std::string::npos;
}

}  // namespace

std::string extractValue(const std::string& obj, const std::string& key) {
    size_t p = findKey(obj, key);
    if (p == std::string::npos) return "";
    while (p < obj.size() && isspace((unsigned char)obj[p])) p++;
    if (p >= obj.size()) return "";
    if (obj[p] == '"') return readString(obj, p);
    size_t start = p;
    size_t end = start;
    while (end < obj.size() && obj[end] != ',' && obj[end] != '}' && obj[end] != ']') end++;
    while (end > start && isspace((unsigned char)obj[end - 1])) end--;
    return obj.substr(start, end - start);
}

std::string extractObject(const std::string& json, const std::string& key) {
    size_t p = findKey(json, key);
    if (p == std::string::npos) return "";
    while (p < json.size() && isspace((unsigned char)json[p])) p++;
    if (p >= json.size() || json[p] != '{') return "";
    const size_t e = matchBracket(json, p);
    return e == std::string::npos ? "" : json.substr(p, e - p + 1);
}

double toDouble(const std::string& s, double def) {
    if (s.empty()) return def;
    try {
        return std::stod(s);
    } catch (...) {
        return def;
    }
}

int toInt(const std::string& s, int def) {
    if (s.empty()) return def;
    try {
        return std::stoi(s);
    } catch (...) {
        return def;
    }
}

void forEachArrayObject(const std::string& json, const std::string& key,
                        const std::function<void(const std::string&)>& cb) {
    size_t kp = findKey(json, key);
    if (kp == std::string::npos) return;
    size_t lb = json.find('[', kp);
    if (lb == std::string::npos) return;
    size_t rb = matchBracket(json, lb);
    if (rb == std::string::npos) return;
    size_t pos = lb + 1;
    while (pos < rb) {
        if (json[pos] == '"') {
            pos = skipString(json, pos);
            if (pos == std::string::npos) return;
            continue;
        }
        if (json[pos] != '{') {
            ++pos;
            continue;
        }
        size_t oe = matchBracket(json, pos);
        if (oe == std::string::npos || oe > rb) return;
        cb(json.substr(pos, oe - pos + 1));
        pos = oe + 1;
    }
}

std::vector<double> parseNumberArray(const std::string& json, const std::string& key) {
    std::vector<double> out;
    size_t kp = findKey(json, key);
    if (kp == std::string::npos) return out;
    size_t lb = json.find('[', kp);
    if (lb == std::string::npos) return out;
    size_t rb = matchBracket(json, lb);
    if (rb == std::string::npos) return out;
    const char* p = json.c_str() + lb + 1;
    const char* end = json.c_str() + rb;
    while (p < end) {
        if (isspace((unsigned char)*p) || *p == ',') {
            ++p;
            continue;
        }
        char* next = nullptr;
        double v = std::strtod(p, &next);
        if (next == p) return {};  // not a number
        out.push_back(v);
        p = next;
    }
    return out;
}

std::string escape(const std::string& s) {
    std::string out;
    out.reserve(s.size());
    for (char c : s) {
        switch (c) {
            case '"': out += "\\\""; break;
            case '\\': out += "\\\\"; break;
            case '\n': out += "\\n"; break;
            case '\t': out += "\\t"; break;
            case '\r': out += "\\r"; break;
            default:
                if ((unsigned char)c < 0x20) {
                    char buf[8];
                    snprintf(buf, sizeof buf, "\\u%04x", (unsigned char)c);
                    out += buf;
                } else
                    out += c;
        }
    }
    return out;
}

}  // namespace json
}  // namespace mech
