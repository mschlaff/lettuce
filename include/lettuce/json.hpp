#pragma once
// Tiny JSON reader, just enough for mission files: objects, arrays,
// numbers, strings, booleans and null. Throws std::runtime_error with the
// byte offset on malformed input.

#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace lettuce {

class JsonValue {
public:
    enum class Type { Null, Bool, Number, String, Array, Object };

    Type type = Type::Null;
    bool b = false;
    double num = 0.0;
    std::string str;
    std::vector<JsonValue> arr;
    std::map<std::string, JsonValue> obj;

    bool isObject() const { return type == Type::Object; }
    bool isArray() const { return type == Type::Array; }

    // Object member, or nullptr if missing / not an object.
    const JsonValue* get(const std::string& key) const;

    // Typed accessors with a default for missing keys. They throw if the key
    // exists but has the wrong type, so typos in values surface as errors.
    double number(const std::string& key, double fallback) const;
    std::string string(const std::string& key, const std::string& fallback) const;
    bool boolean(const std::string& key, bool fallback) const;
};

JsonValue parseJson(const std::string& text);

}  // namespace lettuce
