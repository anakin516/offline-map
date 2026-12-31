#include "waypoint_core.h"

#include <stdlib.h>
#include <string.h>

namespace wp {

const char* categoryKey(uint8_t cat) {
  switch (cat) {
    case CAT_HOME: return "HOME";
    case CAT_PARKING: return "PARKING";
    case CAT_AIRPORT: return "AIRPORT";
    case CAT_FAVORITE: return "FAVORITE";
    default: return "OTHER";
  }
}

const char* categoryNameCn(uint8_t cat) {
  switch (cat) {
    case CAT_HOME: return "家";
    case CAT_PARKING: return "停车";
    case CAT_AIRPORT: return "机场";
    case CAT_FAVORITE: return "收藏";
    default: return "其他";
  }
}

uint8_t categoryFromKey(const char* key) {
  if (!key) return CAT_COUNT;
  if (strcmp(key, "HOME") == 0) return CAT_HOME;
  if (strcmp(key, "PARKING") == 0) return CAT_PARKING;
  if (strcmp(key, "AIRPORT") == 0) return CAT_AIRPORT;
  if (strcmp(key, "FAVORITE") == 0) return CAT_FAVORITE;
  if (strcmp(key, "OTHER") == 0) return CAT_OTHER;
  return CAT_COUNT;
}

void defaultName(uint32_t id, char* out, size_t n) {
  if (!out || n == 0) return;
  snprintf(out, n, "WPT-%03lu", static_cast<unsigned long>(id));
}

namespace {

class JsonIn {
 public:
  explicit JsonIn(FILE* f) : f_(f) {}
  int get() {
    if (peek_ != -2) {
      const int c = peek_;
      peek_ = -2;
      return c;
    }
    return fgetc(f_);
  }
  void unget(int c) { peek_ = c; }
  int skipWs() {
    int c;
    while ((c = get()) != EOF) {
      if (c != ' ' && c != '\t' && c != '\r' && c != '\n') return c;
    }
    return EOF;
  }
  bool expect(char ch) {
    const int c = skipWs();
    return c == ch;
  }

 private:
  FILE* f_;
  int peek_ = -2;
};

bool readString(JsonIn& in, char* out, size_t cap) {
  if (!in.expect('"')) return false;
  size_t n = 0;
  for (;;) {
    int c = in.get();
    if (c == EOF) return false;
    if (c == '"') break;
    if (c == '\\') {
      const int e = in.get();
      if (e == EOF) return false;
      char rep = 0;
      switch (e) {
        case '"': rep = '"'; break;
        case '\\': rep = '\\'; break;
        case '/': rep = '/'; break;
        case 'n': rep = '\n'; break;
        case 't': rep = '\t'; break;
        case 'r': rep = '\r'; break;
        case 'b': rep = '\b'; break;
        case 'f': rep = '\f'; break;
        case 'u': {
          unsigned v = 0;
          for (int i = 0; i < 4; ++i) {
            const int h = in.get();
            if (h == EOF) return false;
            int d;
            if (h >= '0' && h <= '9') {
              d = h - '0';
            } else if (h >= 'a' && h <= 'f') {
              d = h - 'a' + 10;
            } else if (h >= 'A' && h <= 'F') {
              d = h - 'A' + 10;
            } else {
              return false;
            }
            v = (v << 4) | static_cast<unsigned>(d);
          }
          char u[4];
          size_t ul = 0;
          if (v < 0x80) {
            u[ul++] = static_cast<char>(v);
          } else if (v < 0x800) {
            u[ul++] = static_cast<char>(0xC0 | (v >> 6));
            u[ul++] = static_cast<char>(0x80 | (v & 0x3F));
          } else {
            u[ul++] = static_cast<char>(0xE0 | (v >> 12));
            u[ul++] = static_cast<char>(0x80 | ((v >> 6) & 0x3F));
            u[ul++] = static_cast<char>(0x80 | (v & 0x3F));
          }
          for (size_t k = 0; k < ul; ++k) {
            if (out && n + 1 < cap) out[n++] = u[k];
          }
          continue;
        }
        default: return false;
      }
      if (out && n + 1 < cap) out[n++] = rep;
    } else {
      if (out && n + 1 < cap) out[n++] = static_cast<char>(c);
    }
  }
  if (out && cap > 0) out[n] = '\0';
  return true;
}

bool readNumber(JsonIn& in, double& v) {
  char buf[48];
  size_t n = 0;
  int c = in.skipWs();
  if (c == EOF) return false;
  while (c != EOF && n + 1 < sizeof(buf) &&
         ((c >= '0' && c <= '9') || c == '-' || c == '+' || c == '.' || c == 'e' || c == 'E')) {
    buf[n++] = static_cast<char>(c);
    c = in.get();
  }
  if (c != EOF) in.unget(c);
  if (n == 0) return false;
  buf[n] = '\0';
  char* end = nullptr;
  v = strtod(buf, &end);
  return end != buf && *end == '\0';
}

bool readBool(JsonIn& in, bool& b) {
  int c = in.skipWs();
  if (c == 't') {
    const char* rest = "rue";
    for (int i = 0; i < 3; ++i) {
      if (in.get() != rest[i]) return false;
    }
    b = true;
    return true;
  }
  if (c == 'f') {
    const char* rest = "alse";
    for (int i = 0; i < 4; ++i) {
      if (in.get() != rest[i]) return false;
    }
    b = false;
    return true;
  }
  return false;
}

bool skipValue(JsonIn& in);

bool skipComposite(JsonIn& in, char open, char close) {
  (void)open;
  int c = in.skipWs();
  if (c == close) return true;
  in.unget(c);
  for (;;) {
    if (close == '}' || open == '{') {
      c = in.skipWs();
      if (c != '"') return false;
      in.unget(c);
      if (!readString(in, nullptr, 0)) return false;
      if (!in.expect(':')) return false;
    }
    if (!skipValue(in)) return false;
    c = in.skipWs();
    if (c == ',') continue;
    if (c == close) return true;
    return false;
  }
}

bool skipValue(JsonIn& in) {
  const int c = in.skipWs();
  if (c == EOF) return false;
  if (c == '"') {
    in.unget(c);
    return readString(in, nullptr, 0);
  }
  if (c == '{') return skipComposite(in, '{', '}');
  if (c == '[') return skipComposite(in, '[', ']');
  if (c == 't' || c == 'f') {
    in.unget(c);
    bool b;
    return readBool(in, b);
  }
  if (c == 'n') {
    const char* rest = "ull";
    for (int i = 0; i < 3; ++i) {
      if (in.get() != rest[i]) return false;
    }
    return true;
  }
  in.unget(c);
  double v;
  return readNumber(in, v);
}

bool parseWaypoint(JsonIn& in, Waypoint& w) {
  if (!in.expect('{')) return false;
  bool hasId = false, hasLat = false, hasLon = false, hasAltVal = false, hasAltFlag = false;
  bool altFlag = false;
  double altVal = 0.0;
  for (;;) {
    int c = in.skipWs();
    if (c == '}') break;
    if (c != '"') return false;
    in.unget(c);
    char key[24];
    if (!readString(in, key, sizeof(key))) return false;
    if (!in.expect(':')) return false;
    if (strcmp(key, "id") == 0) {
      double v = 0.0;
      if (!readNumber(in, v) || v < 0.0 || v > 4294967295.0) return false;
      w.id = static_cast<uint32_t>(v);
      hasId = true;
    } else if (strcmp(key, "name") == 0) {
      if (!readString(in, w.name, sizeof(w.name))) return false;
    } else if (strcmp(key, "note") == 0) {
      if (!readString(in, w.note, sizeof(w.note))) return false;
    } else if (strcmp(key, "latitude") == 0) {
      double v = 0.0;
      if (!readNumber(in, v)) return false;
      w.lat = v;
      hasLat = true;
    } else if (strcmp(key, "longitude") == 0) {
      double v = 0.0;
      if (!readNumber(in, v)) return false;
      w.lon = v;
      hasLon = true;
    } else if (strcmp(key, "has_altitude") == 0) {
      bool b = false;
      if (!readBool(in, b)) return false;
      altFlag = b;
      hasAltFlag = true;
    } else if (strcmp(key, "altitude") == 0) {
      double v = 0.0;
      if (!readNumber(in, v)) return false;
      altVal = v;
      hasAltVal = true;
    } else if (strcmp(key, "category") == 0) {
      char cat[20];
      if (!readString(in, cat, sizeof(cat))) return false;
      const uint8_t k = categoryFromKey(cat);
      if (k < CAT_COUNT) w.category = k;
    } else if (strcmp(key, "created_at") == 0) {
      double v = 0.0;
      if (!readNumber(in, v) || v < 0.0 || v > 4294967295.0) return false;
      w.createdAt = static_cast<uint32_t>(v);
    } else {
      if (!skipValue(in)) return false;
    }
    c = in.skipWs();
    if (c == ',') continue;
    if (c == '}') break;
    return false;
  }
  if (!hasId || !hasLat || !hasLon || w.id == 0) return false;
  if (!(w.lat >= -90.0 && w.lat <= 90.0) || !(w.lon >= -180.0 && w.lon <= 180.0)) return false;
  if (hasAltFlag) {
    w.hasAltitude = altFlag && hasAltVal;
    if (w.hasAltitude) w.altitudeM = static_cast<float>(altVal);
  } else if (hasAltVal) {
    w.hasAltitude = true;
    w.altitudeM = static_cast<float>(altVal);
  } else {
    w.hasAltitude = false;
    w.altitudeM = 0.0f;
  }
  return true;
}

void writeEscaped(FILE* f, const char* s) {
  fputc('"', f);
  for (const unsigned char* p = reinterpret_cast<const unsigned char*>(s ? s : ""); *p; ++p) {
    const unsigned char ch = *p;
    if (ch == '"' || ch == '\\') {
      fputc('\\', f);
      fputc(ch, f);
    } else if (ch == '\n') {
      fputs("\\n", f);
    } else if (ch == '\r') {
      fputs("\\r", f);
    } else if (ch == '\t') {
      fputs("\\t", f);
    } else if (ch < 0x20) {
      fprintf(f, "\\u%04x", ch);
    } else {
      fputc(ch, f);
    }
  }
  fputc('"', f);
}

bool fileExists(const char* path) {
  FILE* f = fopen(path, "rb");
  if (!f) return false;
  fclose(f);
  return true;
}

}  // namespace

bool jsonSerialize(FILE* f, const Waypoint* arr, size_t n) {
  if (!f) return false;
  fputs("{\n  \"version\": 1,\n  \"waypoints\": [", f);
  for (size_t i = 0; i < n; ++i) {
    const Waypoint& w = arr[i];
    const uint8_t cat = (w.category < CAT_COUNT) ? w.category : static_cast<uint8_t>(CAT_OTHER);
    fputs(i == 0 ? "\n" : ",\n", f);
    fprintf(f, "    {\"id\": %lu, \"name\": ", static_cast<unsigned long>(w.id));
    writeEscaped(f, w.name);
    fputs(", \"note\": ", f);
    writeEscaped(f, w.note);
    fprintf(f, ", \"latitude\": %.7f, \"longitude\": %.7f", w.lat, w.lon);
    if (w.hasAltitude) {
      fprintf(f, ", \"has_altitude\": true, \"altitude\": %.1f", static_cast<double>(w.altitudeM));
    } else {
      fputs(", \"has_altitude\": false", f);
    }
    fprintf(f, ", \"category\": \"%s\", \"created_at\": %lu}", categoryKey(cat),
            static_cast<unsigned long>(w.createdAt));
  }
  fputs(n ? "\n  ]\n}\n" : "]\n}\n", f);
  return !ferror(f);
}

bool jsonParse(FILE* f, Waypoint* out, size_t cap, size_t* outN) {
  if (outN) *outN = 0;
  if (!f) return false;
  JsonIn in(f);
  size_t count = 0;
  bool haveWpArray = false;
  int c = in.skipWs();
  if (c != '{') return false;
  for (;;) {
    c = in.skipWs();
    if (c == '}') break;
    if (c != '"') return false;
    in.unget(c);
    char key[24];
    if (!readString(in, key, sizeof(key))) return false;
    if (!in.expect(':')) return false;
    if (strcmp(key, "waypoints") == 0) {
      if (!in.expect('[')) return false;
      haveWpArray = true;
      c = in.skipWs();
      if (c == ']') {
        // empty array
      } else {
        in.unget(c);
        for (;;) {
          Waypoint w;
          w.category = CAT_OTHER;
          if (!parseWaypoint(in, w)) return false;
          if (out) {
            if (count >= cap) return false;  // more records than the caller can hold
            out[count] = w;
          }
          count++;
          c = in.skipWs();
          if (c == ',') continue;
          if (c == ']') break;
          return false;
        }
      }
    } else {
      if (!skipValue(in)) return false;
    }
    c = in.skipWs();
    if (c == ',') continue;
    if (c == '}') break;
    return false;
  }
  if (in.skipWs() != EOF) return false;  // trailing garbage
  if (!haveWpArray) return false;
  if (outN) *outN = count;
  return true;
}

bool loadFile(const char* path, Waypoint* out, size_t cap, size_t* outN) {
  if (outN) *outN = 0;
  if (!path) return false;
  FILE* f = fopen(path, "rb");
  if (!f) return false;
  const bool ok = jsonParse(f, out, cap, outN);
  fclose(f);
  return ok;
}

bool validateFile(const char* path, size_t* countOut) {
  if (countOut) *countOut = 0;
  if (!path) return false;
  FILE* f = fopen(path, "rb");
  if (!f) return false;
  const bool ok = jsonParse(f, nullptr, 0, countOut);
  fclose(f);
  return ok;
}

bool saveFile(const char* path, const Waypoint* arr, size_t n) {
  if (!path || (n > 0 && !arr)) return false;
  char tmp[96];
  char bak[96];
  snprintf(tmp, sizeof(tmp), "%s.tmp", path);
  snprintf(bak, sizeof(bak), "%s.bak", path);
  FILE* f = fopen(tmp, "wb");
  if (!f) return false;
  bool ok = jsonSerialize(f, arr, n);
  if (ok) ok = (fflush(f) == 0) && (ferror(f) == 0);
  if (fclose(f) != 0) ok = false;
  if (!ok) {
    remove(tmp);
    return false;
  }
  // verify the temp file before touching the real one
  size_t vc = 0;
  if (!validateFile(tmp, &vc) || vc != n) {
    remove(tmp);
    return false;
  }
  const bool hadOld = fileExists(path);
  if (hadOld) {
    remove(bak);
    if (rename(path, bak) != 0) {
      remove(tmp);
      return false;
    }
  }
  if (rename(tmp, path) != 0) {
    if (hadOld) (void)rename(bak, path);  // restore the old file
    remove(tmp);
    return false;
  }
  if (hadOld) remove(bak);
  return true;
}

}  // namespace wp
