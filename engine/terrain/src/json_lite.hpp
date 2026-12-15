// A small JSON reader for the theatre manifest (written by tools/terrain/bake.py).
// Enough of RFC 8259 for that file: objects, arrays, strings (with the usual
// escapes; \u escapes outside ASCII become '?'), numbers, true/false/null.
// Not for untrusted input at scale: recursion depth is bounded, sizes are not.
#pragma once

#include <charconv>
#include <cstddef>
#include <cstdint>
#include <map>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

namespace viper::terrain::json {

struct Value {
    enum class Type : std::uint8_t { Null, Bool, Number, String, Array, Object };
    Type type = Type::Null;
    bool boolean = false;
    double number = 0.0;
    std::string string;
    std::vector<Value> array;
    std::map<std::string, Value, std::less<>> object;

    // Member or nullptr.
    [[nodiscard]] const Value* find(std::string_view key) const {
        if (type != Type::Object) {
            return nullptr;
        }
        const auto it = object.find(key);
        return it == object.end() ? nullptr : &it->second;
    }
    [[nodiscard]] bool is_number() const noexcept { return type == Type::Number; }
    [[nodiscard]] bool is_array() const noexcept { return type == Type::Array; }
};

class Parser {
public:
    explicit Parser(std::string_view text) : s_(text) {}

    // Parses the whole text; false (with error()) on any syntax error.
    bool parse(Value& out) {
        if (!value(out, 0)) {
            return false;
        }
        skip();
        if (i_ != s_.size()) {
            return fail("trailing characters");
        }
        return true;
    }
    [[nodiscard]] const std::string& error() const noexcept { return error_; }

private:
    static constexpr int kMaxDepth = 64;

    bool fail(const char* what) {
        if (error_.empty()) {
            error_ = std::string{what} + " at offset " + std::to_string(i_);
        }
        return false;
    }
    void skip() {
        while (i_ < s_.size() &&
               (s_[i_] == ' ' || s_[i_] == '\n' || s_[i_] == '\r' || s_[i_] == '\t')) {
            ++i_;
        }
    }
    bool literal(std::string_view word) {
        if (s_.substr(i_, word.size()) != word) {
            return fail("bad literal");
        }
        i_ += word.size();
        return true;
    }
    bool string(std::string& out) {
        ++i_;  // opening quote
        while (i_ < s_.size()) {
            const char c = s_[i_++];
            if (c == '"') {
                return true;
            }
            if (c != '\\') {
                out.push_back(c);
                continue;
            }
            if (i_ >= s_.size()) {
                break;
            }
            const char e = s_[i_++];
            switch (e) {
                case '"': out.push_back('"'); break;
                case '\\': out.push_back('\\'); break;
                case '/': out.push_back('/'); break;
                case 'b': out.push_back('\b'); break;
                case 'f': out.push_back('\f'); break;
                case 'n': out.push_back('\n'); break;
                case 'r': out.push_back('\r'); break;
                case 't': out.push_back('\t'); break;
                case 'u': {
                    if (i_ + 4 > s_.size()) {
                        return fail("short \\u escape");
                    }
                    unsigned code = 0;
                    const auto r = std::from_chars(s_.data() + i_, s_.data() + i_ + 4, code, 16);
                    if (r.ec != std::errc{} || r.ptr != s_.data() + i_ + 4) {
                        return fail("bad \\u escape");
                    }
                    i_ += 4;
                    out.push_back(code < 0x80 ? static_cast<char>(code) : '?');
                    break;
                }
                default: return fail("bad escape");
            }
        }
        return fail("unterminated string");
    }
    bool number(double& out) {
        const std::size_t start = i_;
        while (i_ < s_.size()) {
            const char c = s_[i_];
            if ((c >= '0' && c <= '9') || c == '-' || c == '+' || c == '.' || c == 'e' ||
                c == 'E') {
                ++i_;
            } else {
                break;
            }
        }
        const auto r = std::from_chars(s_.data() + start, s_.data() + i_, out);
        if (r.ec != std::errc{} || r.ptr != s_.data() + i_) {
            return fail("bad number");
        }
        return true;
    }
    bool value(Value& v, int depth) {
        if (depth > kMaxDepth) {
            return fail("nested too deeply");
        }
        skip();
        if (i_ >= s_.size()) {
            return fail("unexpected end");
        }
        const char c = s_[i_];
        if (c == '{') {
            v.type = Value::Type::Object;
            ++i_;
            skip();
            if (i_ < s_.size() && s_[i_] == '}') {
                ++i_;
                return true;
            }
            for (;;) {
                skip();
                if (i_ >= s_.size() || s_[i_] != '"') {
                    return fail("expected a key");
                }
                std::string key;
                if (!string(key)) {
                    return false;
                }
                skip();
                if (i_ >= s_.size() || s_[i_] != ':') {
                    return fail("expected ':'");
                }
                ++i_;
                Value member;
                if (!value(member, depth + 1)) {
                    return false;
                }
                v.object.insert_or_assign(std::move(key), std::move(member));
                skip();
                if (i_ < s_.size() && s_[i_] == ',') {
                    ++i_;
                    continue;
                }
                if (i_ < s_.size() && s_[i_] == '}') {
                    ++i_;
                    return true;
                }
                return fail("expected ',' or '}'");
            }
        }
        if (c == '[') {
            v.type = Value::Type::Array;
            ++i_;
            skip();
            if (i_ < s_.size() && s_[i_] == ']') {
                ++i_;
                return true;
            }
            for (;;) {
                Value item;
                if (!value(item, depth + 1)) {
                    return false;
                }
                v.array.push_back(std::move(item));
                skip();
                if (i_ < s_.size() && s_[i_] == ',') {
                    ++i_;
                    continue;
                }
                if (i_ < s_.size() && s_[i_] == ']') {
                    ++i_;
                    return true;
                }
                return fail("expected ',' or ']'");
            }
        }
        if (c == '"') {
            v.type = Value::Type::String;
            return string(v.string);
        }
        if (c == 't') {
            v.type = Value::Type::Bool;
            v.boolean = true;
            return literal("true");
        }
        if (c == 'f') {
            v.type = Value::Type::Bool;
            return literal("false");
        }
        if (c == 'n') {
            return literal("null");
        }
        v.type = Value::Type::Number;
        return number(v.number);
    }

    std::string_view s_;
    std::size_t i_ = 0;
    std::string error_;
};

}  // namespace viper::terrain::json
