// voice_commands.h: what was said (text from tools/voice_listen.swift) to rc_remote3's commands.
//
// "forward", "find Mickey": a command counts only when it is the whole sentence, so that talk ("I went
// back to the left") does nothing. The name may come first ("Robu, forward"), then also after other words.
// "stop" and "halt" count anywhere.
//
// The recogniser reports a phrase several times while it is spoken ("part") and once at the end
// ("final"), so a command is carried out once per phrase:
//   stop                       at once, wherever it is in the phrase; it drops what came before it
//   moves, speed, camera angle when the text has not changed for VOICE_SETTLE_MS, or at the end
//   one word without the name  when its sentence ends, or unchanged for VOICE_ALONE_MS ("right, so ...")
//   what has an "off"          at the end, or unchanged for VOICE_END_MS: "find Mickey" may become
//                              "find Mickey off"
// Each word may come with its age, "forward@850" (ms since it was spoken). What is understood later than
// VOICE_LATE_MS is given as "late <command>", not to be carried out, except stop and off.
// tools/voice_test.cpp tests this (make VOICE_TEST).

#ifndef VOICE_COMMANDS_H
#define VOICE_COMMANDS_H

#include <cctype>
#include <cstring>
#include <initializer_list>
#include <string>
#include <vector>

static const unsigned VOICE_SETTLE_MS = 300;
static const unsigned VOICE_ALONE_MS = 1000;
static const unsigned VOICE_END_MS = 1500;
static const unsigned VOICE_REPEAT_MS = 1000;   // the same command again sooner than this: said once, reported twice

static const unsigned VOICE_LATE_MS = 2500;

struct VoiceCommand {
    std::string what;     // stop, forward, back, left, right, faster, slower, centre, look <way>,
                          // seek|follow|auto|camera 0|1
    unsigned settle = VOICE_SETTLE_MS;   // the text unchanged for this long, or final
    unsigned age = 0;     // of its last word, ms
};

// the commands in a text, in order
static std::vector<VoiceCommand> voice_parse(const std::string& text) {
    std::vector<std::string> w;
    std::vector<unsigned> age;
    std::vector<bool> dot;   // the last word of a sentence
    std::string t;
    bool number = false;   // in an age
    for (char ch : text + " ") {
        unsigned char c = (unsigned char)ch;
        if (c == '@') {
            if (!t.empty()) { w.push_back(t); t.clear(); }
            age.resize(w.size(), 0);
            number = true;
            continue;
        }
        if (number && isdigit(c)) {
            if (!age.empty() && age.back() < 100000000) age.back() = age.back() * 10 + (c - '0');
            continue;
        }
        number = false;
        if (isalnum(c) || c >= 0x80) t += (char)tolower(c);
        else if (c == '\'') continue;
        else {
            if (!t.empty()) { w.push_back(t); t.clear(); }
            dot.resize(w.size(), false);
            if ((c == '.' || c == '!' || c == '?') && !w.empty()) dot[w.size() - 1] = true;
        }
    }
    size_t n = w.size();
    age.resize(n, 0);
    dot.resize(n, false);
    auto in = [&](size_t i, std::initializer_list<const char*> list) {
        if (i < n) for (const char* s : list) if (w[i] == s) return true;
        return false;
    };
    // the name, and what recognisers make of it. The real words among them wait for the phrase's end
    auto odd_name = [&](size_t i) { return in(i, {"robot", "rover", "robert"}); };
    auto name = [&](size_t i) {   // r, o or u, then b (or what is heard for it), then a vowel: robu, robbo, rova, rogu
        if (odd_name(i)) return true;
        if (i >= n || w[i].size() < 4 || w[i].size() > 5) return false;
        const std::string& s = w[i];
        size_t k = 3 + (s[2] == s[3]);
        if (s[0] != 'r' || !strchr("ou", s[1]) || !strchr("bvgph", s[2]) || k >= s.size()) return false;
        std::string end = s.substr(k);
        return end == "u" || end == "o" || end == "a" || end == "oo" || end == "ou";
    };
    auto stop = [&](size_t i) { return in(i, {"stop", "halt"}); };
    std::vector<VoiceCommand> out;
    size_t fresh = 0;   // where a command may begin without the name
    for (size_t i = 0; i < n; i++) {
        if (i > 0 && dot[i - 1]) fresh = i;
        if (stop(i)) { out.push_back({"stop", 0, 0}); fresh = i + 1; continue; }
        bool named = true;
        size_t j = i + 1;
        if (!name(i)) {
            if (in(i, {"ro", "row", "rob"}) && in(i + 1, {"bu", "boo"})) j = i + 2;   // "row boo"
            else if (i == fresh) { named = false; j = i; }
            else continue;
        }
        bool odd = odd_name(i);
        while (in(j, {"please", "go", "turn", "move", "drive", "now"})) j++;
        std::string what;
        bool mode = false;
        if (in(j, {"forward", "forwards", "ahead"})) { what = "forward"; j++; }
        else if (in(j, {"back", "backward", "backwards", "reverse"})) { what = "back"; j++; }
        else if (in(j, {"left"})) { what = "left"; j++; }
        else if (in(j, {"right"})) { what = "right"; j++; }
        else if (in(j, {"faster"})) { what = "faster"; j++; }
        else if (in(j, {"slower"})) { what = "slower"; j++; }
        else if (in(j, {"centre", "center"})) { what = "centre"; j++; }
        else if (in(j, {"look"}) && in(j + 1, {"left", "right", "up", "down"})) { what = "look " + w[j + 1]; j += 2; }
        else if (in(j, {"look"}) && in(j + 1, {"ahead", "straight", "forward"})) { what = "centre"; j += 2; }
        else if (in(j, {"find", "follow"}) && j + 1 < n && w[j + 1][0] == 'm') {   // Mickey, Micky, Mivi, my, me...
            what = w[j] == "find" ? "seek" : "follow";
            mode = true;
            j += 2;
            if (in(j, {"mouse"})) j++;
        }
        else if (in(j, {"avoid"}) && in(j + 1, {"obstacles", "obstacle"})) { what = "auto"; mode = true; j += 2; }
        else if (in(j, {"camera"}) && in(j + 1, {"on", "off"})) { what = "camera"; mode = true; j++; }
        else if (in(j, {"cameron", "cameroon", "cameroun"})) { what = "camera"; mode = true; j++; }   // "camera on"
        if (what.empty()) continue;
        if (mode) {
            bool off = in(j, {"off"});
            if (off || in(j, {"on"})) j++;
            what += off ? " 0" : " 1";
        }
        while (in(j, {"please"}) || (named && in(j, {"now"}))) j++;   // ("right now" is talk)
        if (j < n && !dot[j - 1] && !name(j) && !stop(j)) continue;   // more follows: talk, not a command
        bool alone = !named && j - i == 1 && !dot[j - 1];
        out.push_back({what, j < n ? VOICE_SETTLE_MS : odd ? 1000000000 : mode ? VOICE_END_MS : alone ? VOICE_ALONE_MS : VOICE_SETTLE_MS, age[j - 1]});
        // the recogniser sometimes writes a word said once twice, up to 0.84 s apart (measured 2026-12-27)
        size_t k = out.size();
        if (k > 1 && out[k - 2].what == what && out[k - 2].age && out[k - 2].age < out[k - 1].age + VOICE_REPEAT_MS)
            out.erase(out.end() - 2);
        i = j - 1;
        fresh = j;
    }
    return out;
}

// the phrase being spoken: gives each command once
class VoicePhrase {
public:
    // a line from the recogniser; now in ms. Returns what to do at once
    std::vector<std::string> heard(const std::string& text, bool final, unsigned now) {
        std::vector<std::string> run;
        if (text_.empty()) first_ = true;
        std::string plain;   // the ages change all the time
        for (size_t i = 0; i < text.size(); i++) {
            if (text[i] == '@') while (i + 1 < text.size() && isdigit((unsigned char)text[i + 1])) i++;
            else plain += text[i];
        }
        if (plain != text_) changed_ = now;
        text_ = plain;
        list_ = voice_parse(text);
        heard_at_ = now;
        size_t i = next(), stop = list_.size();
        for (size_t k = i; k < list_.size(); k++) if (list_[k].what == "stop") stop = k;
        if (stop < list_.size()) {
            run.push_back("stop");
            for (; i <= stop; i++) done_.push_back(list_[i].what);
        }
        if (final) {
            for (; i < list_.size(); i++) run.push_back(timely(list_[i]));
            clear();
        }
        return once(run, now);
    }
    // called often: what has settled
    std::vector<std::string> settled(unsigned now) {
        std::vector<std::string> run;
        for (size_t i = next(); i < list_.size() && now - changed_ >= list_[i].settle; i++) {
            run.push_back(timely(list_[i], now - heard_at_));
            done_.push_back(list_[i].what);
        }
        return once(run, now);
    }
    void clear() { text_.clear(); list_.clear(); done_.clear(); }

private:
    // the first command in the text not carried out yet. By what they are, not by their number: the text changes,
    // and words already acted on may leave it ("Right Find Micky" became "Find Mickey")
    size_t next() const {
        size_t d = 0, after = 0;
        for (size_t i = 0; i < list_.size(); i++)
            for (size_t k = d; k < done_.size(); k++)
                if (done_[k] == list_[i].what) { d = k + 1; after = i + 1; break; }
        return after;
    }
    static std::string timely(const VoiceCommand& c, unsigned waited = 0) {
        const std::string& w = c.what;
        bool off = w.size() > 2 && w.compare(w.size() - 2, 2, " 0") == 0;
        return c.age + waited > VOICE_LATE_MS + (c.settle == VOICE_END_MS || c.settle == VOICE_ALONE_MS ? c.settle : 0) && w != "stop" && !off ? "late " + w : w;
    }
    std::vector<std::string> once(std::vector<std::string> run, unsigned now) {
        if (run.empty()) return run;
        std::string last = run.back();
        if (first_ && last_ == run[0] && now - last_at_ < VOICE_REPEAT_MS) run.erase(run.begin());
        first_ = false;
        last_ = last;
        last_at_ = now;
        return run;
    }
    std::string text_, last_;
    bool first_ = true;          // nothing carried out yet in this phrase
    unsigned last_at_ = 0;
    std::vector<VoiceCommand> list_;
    std::vector<std::string> done_;   // carried out (or dropped by a stop) in this phrase
    unsigned changed_ = 0, heard_at_ = 0;
};

#endif
