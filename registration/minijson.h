#pragma once

// Minimal JSON reader for model.json (objects, arrays, strings, numbers,
// true/false/null). Header-only, no dependencies.

#include <cstdlib>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace ImageRegistration {
namespace json {

struct Value {
    enum class Type { Null, Bool, Number, String, Array, Object };
    Type type = Type::Null;
    bool b = false;
    double num = 0.0;
    std::string str;
    std::vector<Value> arr;
    std::map<std::string, Value> obj;

    const Value* get(const std::string& key) const {
        if (type != Type::Object) {
            return nullptr;
        }
        auto it = obj.find(key);
        return it == obj.end() ? nullptr : &it->second;
    }
    double numberOr(const std::string& key, double fallback) const {
        const Value* v = get(key);
        return v && v->type == Type::Number ? v->num : fallback;
    }
    std::string stringOr(const std::string& key, const std::string& fallback) const {
        const Value* v = get(key);
        return v && v->type == Type::String ? v->str : fallback;
    }
    bool boolOr(const std::string& key, bool fallback) const {
        const Value* v = get(key);
        return v && v->type == Type::Bool ? v->b : fallback;
    }
};

class Parser {
   public:
    explicit Parser(const std::string& text) : s(text) {}
    bool parse(Value& out, std::string* error) {
        pos = 0;
        if (!value(out, 0)) {
            if (error) {
                *error = "JSON syntax error near offset " + std::to_string(pos);
            }
            return false;
        }
        ws();
        return true;
    }

   private:
    const std::string& s;
    size_t pos = 0;

    void ws() {
        while (pos < s.size() && (s[pos] == ' ' || s[pos] == '\t' || s[pos] == '\n' || s[pos] == '\r')) {
            ++pos;
        }
    }
    bool lit(const char* word) {
        size_t n = 0;
        while (word[n] != 0) {
            if (pos + n >= s.size() || s[pos + n] != word[n]) {
                return false;
            }
            ++n;
        }
        pos += n;
        return true;
    }
    bool string(std::string& out) {
        if (pos >= s.size() || s[pos] != '"') {
            return false;
        }
        ++pos;
        out.clear();
        while (pos < s.size() && s[pos] != '"') {
            char c = s[pos++];
            if (c == '\\') {
                if (pos >= s.size()) {
                    return false;
                }
                const char e = s[pos++];
                switch (e) {
                    case 'n': c = '\n'; break;
                    case 't': c = '\t'; break;
                    case 'r': c = '\r'; break;
                    case 'b': c = '\b'; break;
                    case 'f': c = '\f'; break;
                    case 'u': {
                        if (pos + 4 > s.size()) {
                            return false;
                        }
                        const unsigned long cp = std::strtoul(s.substr(pos, 4).c_str(), nullptr, 16);
                        pos += 4;
                        // UTF-8 encode (BMP only; enough for model.json).
                        if (cp < 0x80) {
                            out += static_cast<char>(cp);
                        } else if (cp < 0x800) {
                            out += static_cast<char>(0xC0 | (cp >> 6));
                            out += static_cast<char>(0x80 | (cp & 0x3F));
                        } else {
                            out += static_cast<char>(0xE0 | (cp >> 12));
                            out += static_cast<char>(0x80 | ((cp >> 6) & 0x3F));
                            out += static_cast<char>(0x80 | (cp & 0x3F));
                        }
                        continue;
                    }
                    default: c = e; break;
                }
            }
            out += c;
        }
        if (pos >= s.size()) {
            return false;
        }
        ++pos;
        return true;
    }
    bool value(Value& v, int depth) {
        if (depth > 64) {
            return false;
        }
        ws();
        if (pos >= s.size()) {
            return false;
        }
        const char c = s[pos];
        if (c == '{') {
            ++pos;
            v.type = Value::Type::Object;
            ws();
            if (pos < s.size() && s[pos] == '}') {
                ++pos;
                return true;
            }
            for (;;) {
                ws();
                std::string key;
                if (!string(key)) {
                    return false;
                }
                ws();
                if (pos >= s.size() || s[pos] != ':') {
                    return false;
                }
                ++pos;
                Value child;
                if (!value(child, depth + 1)) {
                    return false;
                }
                v.obj[key] = std::move(child);
                ws();
                if (pos < s.size() && s[pos] == ',') {
                    ++pos;
                    continue;
                }
                if (pos < s.size() && s[pos] == '}') {
                    ++pos;
                    return true;
                }
                return false;
            }
        }
        if (c == '[') {
            ++pos;
            v.type = Value::Type::Array;
            ws();
            if (pos < s.size() && s[pos] == ']') {
                ++pos;
                return true;
            }
            for (;;) {
                Value child;
                if (!value(child, depth + 1)) {
                    return false;
                }
                v.arr.push_back(std::move(child));
                ws();
                if (pos < s.size() && s[pos] == ',') {
                    ++pos;
                    continue;
                }
                if (pos < s.size() && s[pos] == ']') {
                    ++pos;
                    return true;
                }
                return false;
            }
        }
        if (c == '"') {
            v.type = Value::Type::String;
            return string(v.str);
        }
        if (lit("true")) {
            v.type = Value::Type::Bool;
            v.b = true;
            return true;
        }
        if (lit("false")) {
            v.type = Value::Type::Bool;
            v.b = false;
            return true;
        }
        if (lit("null")) {
            v.type = Value::Type::Null;
            return true;
        }
        const char* begin = s.c_str() + pos;
        char* end = nullptr;
        v.num = std::strtod(begin, &end);
        if (end == begin) {
            return false;
        }
        v.type = Value::Type::Number;
        pos += static_cast<size_t>(end - begin);
        return true;
    }
};

}  // namespace json
}  // namespace ImageRegistration
