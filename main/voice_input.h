// voice_input.h: runs the listener (voice_listen.exe, tools/voice_listen.swift) and gives rc_remote3 the
// commands it hears. The listener is a program of its own: if it fails, only the voice control ends.
// The main loop calls poll(); nothing here waits. macOS only: elsewhere start() says so.

#ifndef VOICE_INPUT_H
#define VOICE_INPUT_H

#include <csignal>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>
#include <fcntl.h>
#include <sys/wait.h>
#include <unistd.h>
#ifdef __APPLE__
#include <spawn.h>
#endif
#include "voice_commands.h"

extern char** environ;

class VoiceInput {
public:
    ~VoiceInput() { stop(); }
    bool on() const { return pid_ > 0; }
    bool ready() const { return on() && ready_; }
    const std::string& heard() const { return heard_; }   // the phrase heard last
    int count() const { return count_; }                  // goes up with everything heard
    const std::string& error() const { return error_; }   // why it ended by itself

    void clear_error() { error_.clear(); }

    // exe: voice_listen.exe; mic: the Mac's microphone, else the sound given to sound()
    bool start(const std::string& exe, bool mic) {
        if (on()) return true;
        mic_ = mic;
        error_.clear();
        heard_.clear();
        line_.clear();
        out_.clear();
        phrase_.clear();
        ready_ = false;
#ifdef __APPLE__
        if (access(exe.c_str(), X_OK) != 0) { error_ = "voice_listen.exe is missing (it needs macOS 26: make REMOTE)"; return false; }
        int in[2], res[2];
        if (pipe(in) != 0) { error_ = strerror(errno); return false; }
        if (pipe(res) != 0) { error_ = strerror(errno); close(in[0]); close(in[1]); return false; }
        posix_spawn_file_actions_t fa;
        posix_spawnattr_t at;
        posix_spawn_file_actions_init(&fa);
        posix_spawn_file_actions_adddup2(&fa, in[0], 0);
        posix_spawn_file_actions_adddup2(&fa, res[1], 1);
        posix_spawn_file_actions_addopen(&fa, 2, "/dev/null", O_WRONLY, 0);
        posix_spawnattr_init(&at);
        // it gets none of the remote's sockets, and Ctrl-C in the terminal does not reach it
        posix_spawnattr_setflags(&at, POSIX_SPAWN_CLOEXEC_DEFAULT | POSIX_SPAWN_SETPGROUP);
        char* argv[] = {(char*)exe.c_str(), (char*)(mic ? "mic" : "stdin"), nullptr};
        int e = posix_spawn(&pid_, exe.c_str(), &fa, &at, argv, environ);
        posix_spawn_file_actions_destroy(&fa);
        posix_spawnattr_destroy(&at);
        close(in[0]);
        close(res[1]);
        to_ = in[1];
        from_ = res[0];
        for (int fd : {to_, from_}) {
            fcntl(fd, F_SETFL, O_NONBLOCK);
            fcntl(fd, F_SETFD, FD_CLOEXEC);
        }
        if (e != 0) { pid_ = -1; stop(); error_ = strerror(e); return false; }
        return true;
#else
        (void)exe;
        error_ = "voice control needs a Mac";
        return false;
#endif
    }
    void stop() {
        if (pid_ > 0) {
            kill(pid_, SIGKILL);   // it keeps nothing that could be lost
            waitpid(pid_, nullptr, 0);
        }
        pid_ = -1;
        for (int* fd : {&to_, &from_}) {
            if (*fd >= 0) close(*fd);
            *fd = -1;
        }
        ready_ = false;
    }
    // 16 kHz mono sound (the iPad's)
    void sound(const std::vector<int16_t>& s, unsigned now) {
        if (!on() || mic_ || s.empty()) return;
        out_.append((const char*)s.data(), s.size() * 2);
        sound_at_ = quiet_at_ = now;
    }
    // the commands heard since the last call
    std::vector<std::string> poll(unsigned now) {
        std::vector<std::string> run;
        if (!on()) return run;
        if (!mic_) {
            // the button let go: silence for a while, so that the recogniser sees that the phrase has ended
            if (now - sound_at_ < 4000 && now - quiet_at_ >= 300) {
                out_.append(2 * 1600, '\0');   // 0.1 s
                quiet_at_ += 100;
            }
            while (!out_.empty()) {
                ssize_t n = write(to_, out_.data(), out_.size());
                if (n <= 0) break;
                out_.erase(0, (size_t)n);
            }
            if (out_.size() > 5 * 32000) { stop(); error_ = "it does not keep up"; return run; }
        }
        char b[4096];
        ssize_t n;
        while ((n = read(from_, b, sizeof(b))) > 0) line_.append(b, (size_t)n);
        bool ended = n == 0;
        for (size_t e; (e = line_.find('\n')) != std::string::npos; line_.erase(0, e + 1)) {
            std::string l = line_.substr(0, e);
            size_t sp = l.find(' ');
            std::string kind = l.substr(0, sp), text = sp == std::string::npos ? "" : l.substr(sp + 1);
            text.erase(0, text.find_first_not_of(' '));
            std::string shown;   // without the words' ages and doubled spaces
            for (size_t i = 0; i < text.size(); i++) {
                if (text[i] == '@') while (i + 1 < text.size() && isdigit((unsigned char)text[i + 1])) i++;
                else if (text[i] != ' ' || (!shown.empty() && shown.back() != ' ')) shown += text[i];
            }
            if (kind == "ready") ready_ = true;
            else if (kind == "error") error_ = text;
            else if (kind == "part" || kind == "final") {
                if (!shown.empty()) { heard_ = shown; count_++; }
                for (std::string& c : phrase_.heard(text, kind == "final", now)) run.push_back(c);
            }
        }
        for (std::string& c : phrase_.settled(now)) run.push_back(c);
        if (ended) {
            std::string why = error_;
            stop();
            error_ = why.empty() ? "the listener stopped" : why;
        }
        return run;
    }

private:
    pid_t pid_ = -1;
    int to_ = -1, from_ = -1;
    bool mic_ = true, ready_ = false;
    std::string line_, out_, heard_, error_;
    int count_ = 0;
    unsigned sound_at_ = 0, quiet_at_ = 0;
    VoicePhrase phrase_;
};

#endif
