// voice_listen: turns speech into text for rc_remote3's voice control (main/voice_input.h starts it).
//
// Apple's on-device recogniser (SpeechAnalyzer, macOS 26 or later): the sound is analysed on this Mac,
// is never sent anywhere and never saved. A program of its own, so that nothing that goes wrong in
// it can stop the remote while ROBU drives.
//
//   voice_listen.exe mic          listens to the Mac's microphone
//   voice_listen.exe stdin        listens to 16 kHz mono 16-bit sound on its standard input (tests)
//   ROBU_VOICE_LANG=en_US         the language (default: this Mac's, if English, else en_US)
//
// It writes one line per event on standard output:
//   ready <language>              listening from now on
//   part <text>                   what it heard so far of the present phrase (it may still change)
//   final <text>                  the phrase, as it stays
//                                 (each word is followed by @ and how long ago it was spoken, ms)
//   error <text>                  it cannot listen (it ends then)
// It ends when the remote does: its parent has gone, or (stdin) the sound ends.
import AVFoundation
import Speech

func say(_ s: String) {
    let line = Array((s.replacingOccurrences(of: "\n", with: " ") + "\n").utf8)
    if write(1, line, line.count) < 0 { exit(0) }   // nobody reads it any more
}
func fail(_ s: String) -> Never { say("error " + s); exit(1) }

// buffers from the microphone, in the format the recogniser wants
final class Mic: @unchecked Sendable {
    let engine = AVAudioEngine()

    func start(_ want: AVAudioFormat, _ out: @escaping (AVAudioPCMBuffer) -> Void) throws {
        let have = engine.inputNode.outputFormat(forBus: 0)
        guard have.sampleRate > 0, let conv = AVAudioConverter(from: have, to: want) else { fail("no microphone") }
        conv.primeMethod = .none
        engine.inputNode.installTap(onBus: 0, bufferSize: 2048, format: have) { buf, _ in
            let room = AVAudioFrameCount(Double(buf.frameLength) * want.sampleRate / have.sampleRate) + 32
            guard let res = AVAudioPCMBuffer(pcmFormat: want, frameCapacity: room) else { return }
            var given = false
            var err: NSError?
            conv.convert(to: res, error: &err) { _, status in
                status.pointee = given ? .noDataNow : .haveData
                given = true
                return buf
            }
            if err == nil && res.frameLength > 0 { out(res) }
        }
        engine.prepare()
        try engine.start()
    }
}

// how much sound the recogniser was given
final class Progress: @unchecked Sendable {
    private let lock = NSLock()
    private var fed = 0.0
    func add(_ s: Double) { lock.withLock { fed += s } }
    var seconds: Double { lock.withLock { fed } }
}

@main struct VoiceListen {
    static func main() async {
        signal(SIGPIPE, SIG_IGN)
        let mode = CommandLine.arguments.count > 1 ? CommandLine.arguments[1] : "mic"
        let parent = getppid()
        Thread.detachNewThread { while getppid() == parent { usleep(500_000) }; exit(0) }
        do { try await listen(mode) } catch { fail(error.localizedDescription) }
    }

    static func listen(_ mode: String) async throws {
        let env = ProcessInfo.processInfo.environment
        let here = Locale.current.identifier
        let asked = env["ROBU_VOICE_LANG"] ?? (here.hasPrefix("en") ? here : "en_US")
        var found = await SpeechTranscriber.supportedLocale(equivalentTo: Locale(identifier: asked))
        if found == nil { found = await SpeechTranscriber.supportedLocale(equivalentTo: Locale(identifier: "en_US")) }
        guard let locale = found else { fail("no speech recognition for " + asked) }
        // (fastResults: heard within about a second. The dictation recogniser, DictationTranscriber, was worse
        // with the name "Robu" and slower to finish a phrase: tried 2026-12-27. Now and then a phrase is
        // finished only when the next one is spoken; analyzer.finalize() then spoils what follows, so the words'
        // ages are given instead, and voice_commands.h drops what comes too late)
        let module = SpeechTranscriber(locale: locale, transcriptionOptions: [], reportingOptions: [.volatileResults, .fastResults], attributeOptions: [.audioTimeRange])
        let progress = Progress()
        let results = Task { for try await r in module.results {
            let fed = progress.seconds
            var line = r.isFinal ? "final" : "part"
            for run in r.text.runs {
                let word = r.text[run.range].characters.filter { $0 != "@" }
                line += " " + String(word)
                if let t = run.audioTimeRange { line += "@\(max(0, Int((fed - t.end.seconds) * 1000)))" }
            }
            say(line)
        } }
        // the language's model: from this Mac, or once from Apple (a download: no sound is sent)
        if let need = try await AssetInventory.assetInstallationRequest(supporting: [module]) {
            try await need.downloadAndInstall()
        }
        guard let format = await SpeechAnalyzer.bestAvailableAudioFormat(compatibleWith: [module]) else { fail("no sound format") }
        let analyzer = SpeechAnalyzer(modules: [module], options: .init(priority: .userInitiated, modelRetention: .whileInUse))
        try await analyzer.prepareToAnalyze(in: format)
        let (sound, feed) = AsyncStream.makeStream(of: AnalyzerInput.self, bufferingPolicy: .bufferingNewest(100))
        try await analyzer.start(inputSequence: sound)

        let mic = Mic()
        if mode == "stdin" {
            say("ready " + locale.identifier)
            Thread.detachNewThread {
                let n = 1600   // 0.1 s
                let raw = AVAudioFormat(commonFormat: .pcmFormatInt16, sampleRate: 16000, channels: 1, interleaved: true)!
                while true {
                    let d = FileHandle.standardInput.readData(ofLength: n * 2)
                    if d.isEmpty { break }
                    let b = AVAudioPCMBuffer(pcmFormat: raw, frameCapacity: AVAudioFrameCount(n))!
                    b.frameLength = AVAudioFrameCount(d.count / 2)
                    _ = d.withUnsafeBytes { memcpy(b.int16ChannelData![0], $0.baseAddress!, d.count / 2 * 2) }
                    feed.yield(AnalyzerInput(buffer: b))
                    progress.add(Double(b.frameLength) / 16000)
                }
                feed.finish()
            }
            try await analyzer.finalizeAndFinishThroughEndOfInput()
            try await results.value
        } else {
            guard await AVCaptureDevice.requestAccess(for: .audio) else {
                fail("no permission for the microphone: System Settings, Privacy & Security, Microphone: allow the app the remote runs in (Terminal, Visual Studio Code), then start it again")
            }
            try mic.start(format) { feed.yield(AnalyzerInput(buffer: $0)); progress.add(Double($0.frameLength) / format.sampleRate) }
            say("ready " + locale.identifier)
            // another microphone, or a sound setting changed: end; the remote starts it again
            NotificationCenter.default.addObserver(forName: .AVAudioEngineConfigurationChange, object: mic.engine, queue: nil) { _ in
                fail("the microphone changed")
            }
            try await results.value
        }
    }
}
