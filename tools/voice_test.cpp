// voice_test: tests main/voice_commands.h (make VOICE_TEST && ./voice_test.exe)
#include <cstdio>
#include "../main/voice_commands.h"

static int bad = 0;
static std::string join(const std::vector<std::string>& v) {
    std::string s;
    for (const std::string& x : v) s += (s.empty() ? "" : ", ") + x;
    return s;
}
static void expect(const std::string& what, const std::string& got, const std::string& want) {
    if (got == want) return;
    printf("FAIL %s: got [%s], wanted [%s]\n", what.c_str(), got.c_str(), want.c_str());
    bad++;
}
static void phrase(const char* text, const char* want) {
    VoicePhrase p;
    expect(text, join(p.heard(text, true, 0)), want);
}

int main() {
    // the commands
    phrase("Robu, forward.", "forward");      phrase("Robo go back", "back");
    phrase("Robu, turn left.", "left");       phrase("Robot, right.", "right");
    phrase("Stop.", "stop");                  phrase("halt", "stop");
    phrase("Robu, stop.", "stop");            phrase("Robu, faster.", "faster");
    phrase("Robu slower please", "slower");   phrase("Robu, find Micky.", "seek 1");
    phrase("Robu, find Mickey off.", "seek 0"); phrase("Robu, follow Mickey.", "follow 1");
    phrase("Robu, follow Mickey off.", "follow 0"); phrase("Robu, avoid obstacles.", "auto 1");
    phrase("Robu, avoid obstacles off.", "auto 0"); phrase("Robu, camera on.", "camera 1");
    phrase("Robu, Cameroun.", "camera 1");    phrase("Robu, camera off.", "camera 0");
    phrase("Robu, look left.", "look left");  phrase("Robu, look right.", "look right");
    phrase("Robu, look up.", "look up");      phrase("Robu, look down.", "look down");
    phrase("Robu, centre.", "centre");        phrase("row boo forward", "forward");
    phrase("Robu, forward. Robu, back.", "forward, back");
    phrase("Robu, find Mickey. Stop!", "stop");
    phrase("Stop. Robu, back.", "stop, back");
    phrase("Robu, find Mivi.", "seek 1");     phrase("Robu, follow Micki off", "follow 0");
    for (const char* n : {"Rogu", "Robo", "Robbo", "Roba", "Rova", "Roha", "Rubu", "Roboo", "Rover", "Robot"})
        phrase((std::string(n) + ", right.").c_str(), "right");
    for (const char* n : {"Rob", "Robe", "Rope", "Ruby", "Rough", "Rolls", "Roger", "Robin", "Rugby"})
        phrase((std::string(n) + ", right.").c_str(), "");
    phrase("Robu, faster. Robu, faster.", "faster, faster");
    // without the name
    for (const char* c : {"forward", "back", "left", "right", "faster", "slower", "centre", "look left", "look up"})
        phrase((std::string(c) + ".").c_str(), c);
    phrase("Turn left.", "left");             phrase("Go back.", "back");
    phrase("Find Mickey.", "seek 1");         phrase("Find Micky off.", "seek 0");
    phrase("Avoid obstacles.", "auto 1");     phrase("Camera off.", "camera 0");
    phrase("How are you? Forward.", "forward"); phrase("Forward. Left.", "forward, left");
    phrase("Stop. Back.", "stop, back");
    // talk that must do nothing
    for (const char* t : {"", "the robot left the room", "Robu is on the table",
                          "Robu went forward and then back", "I told the robot to go right to the door", "he is a robot",
                          "Robu, camera", "Robu, find", "Robu, find my keys", "Robu, look", "Robu, do not go forward",
                          "Robu, shut down", "Robu, restart", "Robu, left over food", "turn the camera off", "Right, so we go home", "right now", "I am coming back", "go to the left side",
                          "all right", "left and right", "please", "the way forward", "find Mickey a new home",
                          "unstoppable", "stopped", "Robu forward and backward motion is good"})
        phrase(t, "");
    // a phrase as it comes in: each command once, at the right time
    {
        VoicePhrase p;
        expect("part", join(p.heard("Robu, forward", false, 1000)), "");
        expect("not settled", join(p.settled(1200)), "");
        expect("settled", join(p.settled(1300)), "forward");
        expect("once", join(p.settled(1400)) + join(p.heard("Robu, forward.", true, 1900)), "");
        expect("the next phrase", join(p.heard("Robu, forward.", true, 3000)), "forward");
    }
    {
        VoicePhrase p;
        p.heard("Robu, find Mickey", false, 0);
        expect("a mode waits", join(p.settled(900)), "");
        p.heard("Robu,@900 find@700 Mickey@500", false, 950);   // (the ages do not count as a change)
        expect("and becomes off", join(p.heard("Robu, find Mickey off.", true, 1000)), "seek 0");
    }
    {
        VoicePhrase p;
        p.heard("Robu, forward", false, 0);
        expect("stop at once, before it settles", join(p.heard("Robu, forward stop", false, 100)), "stop");
        expect("what came before is dropped", join(p.settled(900)) + join(p.heard("Robu, forward. Stop.", true, 1000)), "");
    }
    {
        VoicePhrase p;
        p.heard("the robot left", false, 0);
        expect("\"robot\" waits", join(p.settled(900)), "");
        expect("talk", join(p.heard("the robot left the room", true, 1000)), "");
    }
    {
        VoicePhrase p;
        p.heard("Robu, forward", false, 0);
        expect("first", join(p.settled(400)), "forward");
        p.heard("Robu, forward. Robu, left", false, 1000);
        expect("second", join(p.settled(1400)), "left");
    }
    {
        VoicePhrase p;
        p.heard("Robu, forward.", true, 5000);
        expect("the same utterance again", join(p.heard("Robu, forward.", true, 5400)), "");
        expect("said again", join(p.heard("Robu, forward.", true, 7000)), "forward");
        expect("another command soon after", join(p.heard("Robu, back.", true, 7300)), "back");
    }
    {
        VoicePhrase p;
        p.heard("Robu, find Mickey", false, 0);
        expect("a mode in a phrase that does not end", join(p.settled(1500)), "seek 1");
        expect("only once", join(p.heard("Robu, find Mickey.", true, 4000)), "");
    }
    {
        VoicePhrase p;
        p.heard("Right", false, 0);
        expect("one word waits", join(p.settled(900)), "");
        expect("talk", join(p.heard("Right, so we go", false, 950)) + join(p.settled(3000)), "");
    }
    {
        VoicePhrase p;
        p.heard("Right", false, 0);
        expect("one word", join(p.settled(1000)), "right");
    }
    {
        VoicePhrase p;
        p.heard("Right.", false, 0);
        expect("one word, the sentence ended", join(p.settled(300)), "right");
    }
    {   // as heard on 2026-12-27: a word already acted on leaves the text
        VoicePhrase p;
        p.heard("Right", false, 0);
        expect("the first", join(p.settled(1000)), "right");
        p.heard("Right Find Micky.@0", false, 2500);
        expect("not yet", join(p.settled(2900)), "");
        expect("the second is not lost", join(p.heard("Find @2339 Mickey.@1259", true, 3500)), "seek 1");
    }
    {
        VoicePhrase p;
        p.heard("Faster.", false, 0);
        expect("faster", join(p.settled(400)), "faster");
        expect("faster again", join(p.heard("Faster. Faster.", true, 2000)), "faster");
    }
    {
        VoicePhrase p;
        p.heard("Forward. Stop. Back", false, 0);
        expect("stop, then back", join(p.settled(1000)), "back");
        expect("nothing twice", join(p.heard("Forward. Stop. Back.", true, 2500)), "");
    }
    // the words' ages
    phrase("Right.@1860 Right.@1020", "right");
    phrase("Faster.@2300 Faster.@900", "faster, faster");
    phrase("Robu,@1200 forward.@700", "forward");
    phrase("Robu,@5900 right.@5400 Robu,@900 find@700 Micky.@400", "late right, seek 1");
    phrase("Robu,@6000 find@5800 Mickey@5500 off.@5200", "seek 0");
    phrase("Stop.@5200", "stop");
    phrase("the@900 robot@800 left@600 the@500 room@400", "");
    printf(bad ? "%d failed\n" : "voice_test: all passed\n", bad);
    return bad ? 1 : 0;
}
