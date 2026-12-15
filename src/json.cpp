#include "lettuce/json.hpp"

#include <cctype>
#include <cstdlib>

namespace lettuce {

namespace {

class Parser {
public:
    explicit Parser(const std::string& s) : s_(s) {}

    JsonValue parseDocument() {
        JsonValue v = parseValue();
        skipWs();
        if (pos_ != s_.size()) fail("unexpected trailing characters");
        return v;
    }

private:
    const std::string& s_;
    std::size_t pos_ = 0;

    [[noreturn]] void fail(const std::string& what) const {
        throw std::runtime_error("JSON error at byte " + std::to_string(pos_) + ": " + what);
    }

    void skipWs() {
        while (pos_ < s_.size() && std::isspace(static_cast<unsigned char>(s_[pos_]))) ++pos_;
    }

    char peek() {
        skipWs();
        if (pos_ >= s_.size()) fail("unexpected end of input");
        return s_[pos_];
    }

    void expect(char c) {
        if (peek() != c) fail(std::string("expected '") + c + "'");
        ++pos_;
    }

    bool consumeLiteral(const char* lit) {
        const std::size_t n = std::char_traits<char>::length(lit);
        if (s_.compare(pos_, n, lit) == 0) {
            pos_ += n;
            return true;
        }
        return false;
    }

    JsonValue parseValue() {
        const char c = peek();
        JsonValue v;
        if (c == '{') return parseObject();
        if (c == '[') return parseArray();
        if (c == '"') {
            v.type = JsonValue::Type::String;
            v.str = parseString();
            return v;
        }
        if (consumeLiteral("true")) { v.type = JsonValue::Type::Bool; v.b = true; return v; }
        if (consumeLiteral("false")) { v.type = JsonValue::Type::Bool; v.b = false; return v; }
        if (consumeLiteral("null")) return v;
        if (c == '-' || std::isdigit(static_cast<unsigned char>(c))) return parseNumber();
        fail("unexpected character");
    }

    JsonValue parseObject() {
        JsonValue v;
        v.type = JsonValue::Type::Object;
        expect('{');
        if (peek() == '}') { ++pos_; return v; }
        while (true) {
            if (peek() != '"') fail("expected a string key");
            std::string key = parseString();
            expect(':');
            v.obj[key] = parseValue();
            const char c = peek();
            ++pos_;
            if (c == '}') return v;
            if (c != ',') fail("expected ',' or '}'");
        }
    }

    JsonValue parseArray() {
        JsonValue v;
        v.type = JsonValue::Type::Array;
        expect('[');
        if (peek() == ']') { ++pos_; return v; }
        while (true) {
            v.arr.push_back(parseValue());
            const char c = peek();
            ++pos_;
            if (c == ']') return v;
            if (c != ',') fail("expected ',' or ']'");
        }
    }

    std::string parseString() {
        expect('"');
        std::string out;
        while (pos_ < s_.size()) {
            const char c = s_[pos_++];
            if (c == '"') return out;
            if (c == '\\') {
                if (pos_ >= s_.size()) break;
                const char e = s_[pos_++];
                switch (e) {
                    case '"': out += '"'; break;
                    case '\\': out += '\\'; break;
                    case '/': out += '/'; break;
                    case 'n': out += '\n'; break;
                    case 't': out += '\t'; break;
                    case 'r': out += '\r'; break;
                    case 'b': out += '\b'; break;
                    case 'f': out += '\f'; break;
                    case 'u': {
                        // Mission names are expected to be ASCII; keep \uXXXX
                        // below 0x80 and replace anything else with '?'.
                        if (pos_ + 4 > s_.size()) fail("bad \\u escape");
                        const long cp = std::strtol(s_.substr(pos_, 4).c_str(), nullptr, 16);
                        pos_ += 4;
                        out += cp < 0x80 ? static_cast<char>(cp) : '?';
                        break;
                    }
                    default: fail("bad escape");
                }
            } else {
                out += c;
            }
        }
        fail("unterminated string");
    }

    JsonValue parseNumber() {
        const char* start = s_.c_str() + pos_;
        char* end = nullptr;
        const double d = std::strtod(start, &end);
        if (end == start) fail("bad number");
        pos_ += static_cast<std::size_t>(end - start);
        JsonValue v;
        v.type = JsonValue::Type::Number;
        v.num = d;
        return v;
    }
};

}  // namespace

const JsonValue* JsonValue::get(const std::string& key) const {
    if (type != Type::Object) return nullptr;
    auto it = obj.find(key);
    return it == obj.end() ? nullptr : &it->second;
}

double JsonValue::number(const std::string& key, double fallback) const {
    const JsonValue* v = get(key);
    if (!v || v->type == Type::Null) return fallback;
    if (v->type != Type::Number) throw std::runtime_error("\"" + key + "\" must be a number");
    return v->num;
}

std::string JsonValue::string(const std::string& key, const std::string& fallback) const {
    const JsonValue* v = get(key);
    if (!v || v->type == Type::Null) return fallback;
    if (v->type != Type::String) throw std::runtime_error("\"" + key + "\" must be a string");
    return v->str;
}

bool JsonValue::boolean(const std::string& key, bool fallback) const {
    const JsonValue* v = get(key);
    if (!v || v->type == Type::Null) return fallback;
    if (v->type != Type::Bool) throw std::runtime_error("\"" + key + "\" must be true or false");
    return v->b;
}

JsonValue parseJson(const std::string& text) { return Parser(text).parseDocument(); }

}  // namespace lettuce
