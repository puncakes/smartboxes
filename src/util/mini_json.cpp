#include "util/mini_json.h"
#include <cctype>

namespace mech {
namespace json {

std::string extractValue(const std::string& obj, const std::string& key) {
    std::string qkey = "\"" + key + "\"";
    size_t p = obj.find(qkey);
    if (p==std::string::npos) return "";
    p = obj.find(":", p);
    if (p==std::string::npos) return "";
    p++;
    while (p<obj.size() && isspace((unsigned char)obj[p])) p++;
    if (p>=obj.size()) return "";
    if (obj[p]=='"') {
        size_t start = p+1;
        size_t end = obj.find('"', start);
        while (end!=std::string::npos && obj[end-1]=='\\') end = obj.find('"', end+1);
        if (end==std::string::npos) return "";
        return obj.substr(start, end-start);
    }
    size_t start = p;
    size_t end = start;
    while (end<obj.size() && obj[end]!=',' && obj[end]!='}' && obj[end]!=']') end++;
    while (start<end && isspace((unsigned char)obj[start])) start++;
    while (end>start && isspace((unsigned char)obj[end-1])) end--;
    return obj.substr(start, end-start);
}

double toDouble(const std::string& s, double def){
    if (s.empty()) return def;
    try { return std::stod(s); } catch(...){ return def; }
}

int toInt(const std::string& s, int def){
    if (s.empty()) return def;
    try { return std::stoi(s); } catch(...){ return def; }
}

void forEachArrayObject(const std::string& json, const std::string& key,
                        const std::function<void(const std::string&)>& cb) {
    size_t kp = json.find("\""+key+"\"");
    if (kp==std::string::npos) return;
    size_t lb = json.find('[', kp);
    if (lb==std::string::npos) return;
    size_t rb = lb;
    int depth=0;
    for (size_t i=lb;i<json.size();++i){
        if (json[i]=='[') depth++;
        else if (json[i]==']') { depth--; if (depth==0){ rb=i; break; } }
    }
    std::string arr = json.substr(lb+1, rb-lb-1);
    size_t pos=0;
    while (pos<arr.size()){
        size_t ob = arr.find('{', pos);
        if (ob==std::string::npos) break;
        int d=0;
        size_t oe=ob;
        for (size_t i=ob;i<arr.size();++i){
            if (arr[i]=='{') d++;
            else if (arr[i]=='}'){ d--; if (d==0){ oe=i; break; } }
        }
        cb(arr.substr(ob, oe-ob+1));
        pos = oe+1;
    }
}

std::string escape(const std::string& s) {
    std::string out;
    out.reserve(s.size());
    for (char c : s) {
        if (c=='"' || c=='\\') out.push_back('\\');
        out.push_back(c);
    }
    return out;
}

} // namespace json
} // namespace mech
