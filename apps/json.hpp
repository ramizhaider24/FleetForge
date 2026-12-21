#pragma once
// Minimal JSON value/parser/writer helpers for the engine server (no external dependency).
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace fj {
struct Value {
  enum Type { Null, Bool, Num, Str, Arr, Obj } type = Null;
  bool b = false;
  double n = 0;
  std::string s;
  std::vector<Value> a;
  std::map<std::string, Value> o;
  bool has(const std::string& k) const { return type == Obj && o.count(k); }
  const Value& at(const std::string& k) const {
    static Value nul;
    auto it = o.find(k);
    return it == o.end() ? nul : it->second;
  }
  double num(double d = 0) const { return type == Num ? n : type == Bool ? (b ? 1 : 0) : d; }
  int integer(int d = 0) const { return type == Num ? static_cast<int>(n) : d; }
  std::string str(const std::string& d = "") const { return type == Str ? s : d; }
  bool boolean(bool d = false) const { return type == Bool ? b : type == Num ? n != 0 : d; }
};

class Parser {
 public:
  explicit Parser(const std::string& t) : t_(t) {}
  Value parse() {
    Value v = value();
    ws();
    if (p_ != t_.size()) throw std::runtime_error("trailing characters");
    return v;
  }

 private:
  void ws() {
    while (p_ < t_.size() && std::isspace(static_cast<unsigned char>(t_[p_]))) ++p_;
  }
  char peek() {
    ws();
    if (p_ >= t_.size()) throw std::runtime_error("unexpected end");
    return t_[p_];
  }
  void expect(char c) {
    if (peek() != c) throw std::runtime_error(std::string("expected ") + c);
    ++p_;
  }
  Value value() {
    char c = peek();
    Value v;
    if (c == '{') {
      ++p_;
      v.type = Value::Obj;
      if (peek() == '}') {
        ++p_;
        return v;
      }
      for (;;) {
        std::string k = string();
        expect(':');
        v.o[k] = value();
        if (peek() == ',') {
          ++p_;
          continue;
        }
        expect('}');
        break;
      }
      return v;
    }
    if (c == '[') {
      ++p_;
      v.type = Value::Arr;
      if (peek() == ']') {
        ++p_;
        return v;
      }
      for (;;) {
        v.a.push_back(value());
        if (peek() == ',') {
          ++p_;
          continue;
        }
        expect(']');
        break;
      }
      return v;
    }
    if (c == '"') {
      v.type = Value::Str;
      v.s = string();
      return v;
    }
    if (t_.compare(p_, 4, "true") == 0) {
      p_ += 4;
      v.type = Value::Bool;
      v.b = true;
      return v;
    }
    if (t_.compare(p_, 5, "false") == 0) {
      p_ += 5;
      v.type = Value::Bool;
      return v;
    }
    if (t_.compare(p_, 4, "null") == 0) {
      p_ += 4;
      return v;
    }
    char* end = nullptr;
    v.n = std::strtod(t_.c_str() + p_, &end);
    if (end == t_.c_str() + p_) throw std::runtime_error("bad value");
    p_ = static_cast<size_t>(end - t_.c_str());
    v.type = Value::Num;
    return v;
  }
  std::string string() {
    expect('"');
    std::string r;
    while (p_ < t_.size() && t_[p_] != '"') {
      char c = t_[p_++];
      if (c == '\\' && p_ < t_.size()) {
        char e = t_[p_++];
        r += e == 'n' ? '\n' : e == 't' ? '\t' : e;
      } else
        r += c;
    }
    if (p_ >= t_.size()) throw std::runtime_error("unterminated string");
    ++p_;
    return r;
  }
  const std::string& t_;
  size_t p_ = 0;
};

inline std::string esc(const std::string& s) {
  std::string r = "\"";
  for (char c : s) {
    if (c == '"' || c == '\\') {
      r += '\\';
      r += c;
    } else if (c == '\n')
      r += "\\n";
    else
      r += c;
  }
  return r + "\"";
}
inline std::string num(double d, int prec = 3) {
  char b[40];
  std::snprintf(b, sizeof b, "%.*f", prec, d);
  return b;
}
}  // namespace fj
