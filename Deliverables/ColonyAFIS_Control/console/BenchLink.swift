import Foundation

// All control decisions are based on complete firmware lines, never BLE packet boundaries.
struct BenchLink {
    var buffer = Data()
    var firmware = "", phase = "Checking firmware", waiting = "v"
    var seconds = 0.0, speed = 0, steering = 0
    var canTurn = false, calibrated = false, motion = "", live = false, eyes = false
    private var timedFinish=false, angleConfirmed=false
    private var whiteStart:(tick:Int,heading:Double)?
    var source="BT"
    var requested=0.0, cycles=0
    var runSeconds:Double {requested>0 ? requested : seconds}
    var hostTimed:Bool {!custom && runSeconds < seconds}
    var custom=false, pendingMs=0
    var durationOK:Bool {
        custom ? (0.5...20).contains(seconds) && (seconds*10).rounded()==seconds*10 : [3,5,10,20].contains(seconds)
    }
    var durationFrame:String {
        let digits=String(format:"%03d",pendingMs/100)
        return "@"+String(decoding:digits.utf8.map{$0-48+75},as:UTF8.self)
    }
    var ready: Bool { !firmware.isEmpty && waiting.isEmpty && motion.isEmpty }
    var state: [String:Any] {
        ["runSeconds":runSeconds,"hostTimed":hostTimed,"custom":custom,"phase":phase,"firmware":firmware,"ready":ready,"seconds":seconds,"speed":speed,
         "steering":steering,"turn":canTurn,"cal":calibrated,"motion":motion,"live":live,"eyes":eyes]
    }
    mutating func lines(_ data:Data) -> [String] {
        buffer.append(data)
        var out=[String]()
        while let i=buffer.firstIndex(of:10) {
            let line=String(decoding:buffer[..<i],as:UTF8.self).trimmingCharacters(in:.whitespacesAndNewlines)
            buffer.removeSubrange(...i)
            if !line.isEmpty {out.append(line)}
        }
        if buffer.count>4096 {buffer.removeAll()}
        return out
    }
    mutating func begin(_ key:String) -> Bool {
        if key=="s" {
            if waiting=="preset" || waiting=="duration" || waiting=="t" || waiting=="p" {seconds=0}
            if waiting=="x" {steering=0;seconds=0}
            waiting="s"; phase="Stopping…"; return true
        }
        guard ready else {return false}
        if key.hasPrefix("time:") {
            guard let n=Int(key.dropFirst(5)), (5...200).contains(n) else {return false}
            requested=0
            if !custom {
                requested=Double(n)/10
                cycles=0
                waiting="preset"; phase="Setting time"
                return true
            }
            pendingMs=n*100; waiting="duration"; phase="Setting time"; return true
        }
        if key=="t" || key=="p" {requested=0}
        switch key {
        case "g","G","round":
            guard durationOK, runSeconds<=seconds, (!hostTimed || key=="g"), (1...3).contains(steering), (1...255).contains(speed), (key=="g" || (canTurn && calibrated)) else {return false}
            timedFinish=false; angleConfirmed=false; whiteStart=nil
            motion=key; phase="Following"; return true
        case "c": calibrated=false; phase="Keep still for 2 s"
        case "p","i","n","x","t": phase="Waiting for robot"
        default:return false
        }
        waiting=key
        return true
    }
    mutating func idle() {
        waiting=""; motion=""; phase=firmware.isEmpty ? "Check firmware" : "Connected"
    }
    // Secondary stop request for a hard recovery swinging away on a straight stripe.
    // The firmware's independent loss timeout still applies if telemetry drops.
    mutating func excessiveRecovery(_ line:String) -> Bool {
        let f=line.components(separatedBy:",")
        guard f.count==8, f[2]=="WHITE", f[3]=="W", f[4]=="W",
              let tick=Int(f[1]), tick>=0, let heading=Double(f[7]), heading.isFinite,
              f[5] != "0", f[6] != "0" else {whiteStart=nil;return false}
        if let start=whiteStart, tick>=start.tick {
            return tick-start.tick>=400 && abs(heading-start.heading)>=20
        }
        whiteStart=(tick,heading)
        return false
    }
    mutating func read(_ line:String) -> String? {
        if line.hasPrefix("# ColonyAFIS ") {
            firmware=""; custom=false; canTurn=false; calibrated=false; seconds=0
            phase="Board reset · reconnect"; waiting="reset"; return nil
        }
        if line.hasPrefix("# all motors off") && (waiting=="s" || !motion.isEmpty) {idle(); return nil}
        if line.hasPrefix("# IMU read failed") || line.hasPrefix("# gyro rejected") || line.hasPrefix("# IMU not found") {
            calibrated=false
            if !motion.isEmpty {return "s"}
            if waiting=="c" || waiting=="i" {idle(); phase="Check IMU"}
        }
        if waiting=="s" {return nil}
        if !motion.isEmpty {
            if calibrated && steering==1 && line.hasPrefix("L,") && excessiveRecovery(line) {
                return "s"
            }
            if motion=="round" {
                if line.hasPrefix("R,") {
                    let f=line.components(separatedBy:",")
                    timedFinish=f.count==12 && f[1]=="TIME_UP" && f[2]=="LEFT_EYE_ON_LINE" &&
                        (Int((seconds*1000).rounded())...Int((seconds*1000).rounded())+250).contains(Int(f[3]) ?? -1)
                    angleConfirmed=false
                }
                if line.hasPrefix("# measured turn deg ") {
                    let deg=Double(line.split(separator:" ").last ?? "") ?? 0
                    angleConfirmed=timedFinish && (165...195).contains(deg)
                }
                if line=="# turn stopped: left eye on stripe" && angleConfirmed && calibrated {
                    motion="g"; phase="Returning"; whiteStart=nil
                    return "g"
                }
            }
            if line.hasPrefix("R,") {
                if motion=="g" {idle()} else {phase="Checking turn"}
            }
            if line.hasPrefix("# timed run complete") {phase="Turning"}
            if motion != "g" && (line.hasPrefix("# turn stopped") || line.hasPrefix("# turn skipped") || line.hasPrefix("# G requires")) {idle()}
            return nil
        }
        if line.hasPrefix("G,") {live=true}
        if line.hasPrefix("N,") {eyes=true}
        switch waiting {
        case "v" where line.hasPrefix("# VER,"):
            let f=line.components(separatedBy:",")
            guard f.count>=4, f[2]=="hw_robot", line.contains("(from \(source),") else {
                phase="Requires hw_robot"; waiting="wrong"; return nil
            }
            firmware=f[1]+" · "+f[3].components(separatedBy:"  (")[0]
            if f.count>4 && f[4].hasPrefix("TIME100+TURN ") {
                custom=true; canTurn=true; waiting="p";return "p"
            }
            waiting="h"; return "h"
        case "h":
            if line.hasPrefix("# G timed follow, turn back to stripe and stop") {canTurn=true}
            if line.hasPrefix("# E,t,") {waiting="p";return "p"}
        case "p" where line.contains("# speed PWM "):
            // A dropped newline can join the tail of help to the status reply.
            let parts=line.components(separatedBy:"# speed PWM ").last!.components(separatedBy:", ")
            speed=Int(parts[0].split(separator:" ").last ?? "") ?? 0
            seconds=Double(parts.first(where:{$0.hasPrefix("line follow run ")})?.split(separator:" ").dropLast().last ?? "") ?? 0
            steering=Int(parts.last?.split(separator:" ").last ?? "") ?? 0
            idle()
        case "c" where line.hasPrefix("# IMU: gyro z bias ") && line.contains("heading set to 0"):
            calibrated=true; idle()
        case "i" where line.hasPrefix("# IMU live "):
            live=line.hasPrefix("# IMU live ON"); idle()
        case "n" where line.hasPrefix("# line follower live "):
            eyes=line.hasPrefix("# line follower live ON"); idle()
        case "duration" where line.hasPrefix("# duration ms "):
            let actual=Int(line.split(separator:" ").dropFirst(3).first ?? "")
            idle()
            if actual==pendingMs && line.contains("(from \(source),") {seconds=Double(pendingMs)/1000}
            else {seconds=0;phase="Time mismatch · refresh"}
            pendingMs=0
        case "preset" where line.hasPrefix("# line following run time "):
            seconds=Double(line.split(separator:" ").dropFirst(5).first ?? "") ?? 0
            cycles+=1
            if seconds == [3.0,5,10,20].first(where:{$0>=requested}) && durationOK {
                idle()
            } else if cycles<4 && durationOK {return "t"}
            else {seconds=0; requested=0;idle();phase="Time mismatch · refresh"}
        case "t" where line.hasPrefix("# line following run time "):
            seconds=Double(line.split(separator:" ").dropFirst(5).first ?? "") ?? 0; idle()
        case "x" where line.hasPrefix("# steering "):
            steering=Int(line.split(separator:" ").dropFirst(2).first ?? "") ?? 0; idle()
        default: break
        }
        return nil
    }
}
