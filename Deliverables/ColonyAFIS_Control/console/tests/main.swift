import Foundation
var b=BenchLink()
func feed(_ line:String) -> String? {b.read(line)}
assert(!b.begin("g"))
assert(b.lines(Data("# VE".utf8)).isEmpty)
let reply=b.lines(Data("R,0.3.0,hw_robot,Dec 11 2026 16:30:53  (from BT, t=144798 ms)\r\n# help\n".utf8))
assert(reply.count==2)
assert(feed(reply[0])=="h")
assert(feed("# E,t,pwm1,pwm2")=="p")
assert(feed("# speed PWM 140, encoders 1,2,3 , ultrasonic 3 cm, line follow run 10 s, steering 1")==nil)
assert(b.seconds==10 && b.speed==140 && b.ready && b.steering==1)
assert(!b.begin("G"))
assert(b.begin("t"))
assert(feed("# line following run time 5 s  (from BT, t=205082 ms)")==nil)
assert(b.seconds==5)
assert(b.begin("g"))
assert(!b.begin("x") && !b.begin("g"))
assert(feed("R,TIME_UP,LEFT_EYE_ON_LINE,5000,1000,4000,0,0,0,-2030,-2040,0.1")==nil && b.ready)
b=BenchLink()
assert(feed(reply[0])=="h")
assert(feed("# G timed follow, turn back to stripe and stop")==nil)
assert(feed("# E,t,pwm1,pwm2")=="p")
assert(feed("# speed PWM 120, encoders 1,2,3 , line follow run 3 s, steering 2")==nil)
assert(b.canTurn && !b.begin("G"))
assert(b.begin("c") && !b.begin("g"))
assert(feed("# IMU: gyro z bias -0.505 deg/s, heading set to 0")==nil)
assert(b.calibrated && b.begin("G"))
assert(feed("R,TIME_UP,LEFT_EYE_ON_LINE,3000,0,3000,0,0,0,100,100,0")==nil && !b.ready)
assert(feed("# timed run complete, turning back to stripe")==nil && !b.ready)
assert(feed("# turn stopped: left eye on stripe")==nil && b.ready)
assert(b.begin("G") && b.begin("s") && !b.ready)
assert(feed("R,STOPPED")==nil && !b.ready)
assert(feed("# all motors off  (from BT, t=12 ms)")==nil && b.ready)
assert(!b.begin("f") && !b.begin("1"))
b=BenchLink()
assert(feed("# VER,0.3.0,hw_team,Dec 11 2026 16:30:53  (from BT, t=10 ms)")==nil && !b.begin("g"))
print("Bluetooth protocol tests passed")
func roundTrip() -> BenchLink {
    var robot=BenchLink()
    robot.firmware="test";robot.idle()
    robot.speed=140;robot.steering=1;robot.seconds=5
    assert(!robot.begin("round"))
    robot.canTurn=true
    assert(!robot.begin("round"))
    robot.calibrated=true
    assert(robot.begin("round"))
    return robot
}
let result="R,TIME_UP,LEFT_EYE_ON_LINE,5004,1000,4004,0,0,0,-2000,-2000,0.1"
let aligned="# turn stopped: left eye on stripe"
let measured="# measured turn deg 178.3"
var trip=roundTrip()
assert(trip.read(result)==nil && !trip.ready)
var interrupted=trip
assert(interrupted.begin("s"))
assert(interrupted.read(measured)==nil && interrupted.read(aligned)==nil)
var missing=trip
assert(missing.read(aligned)==nil && missing.ready)
var bad=trip
assert(bad.read("# measured turn deg 149.0")==nil && bad.read(aligned)==nil)
assert(trip.read(measured)==nil && trip.read(aligned)=="g")
assert(trip.read(aligned)==nil && !trip.ready)
assert(trip.read(result)==nil && trip.ready)
var lost=roundTrip()
assert(lost.read("R,LINE_LOST")==nil && lost.read(measured)==nil && lost.read(aligned)==nil)
var merged=BenchLink()
merged.waiting="p"
assert(merged.read("# k wheel speed control on/of# speed PWM 140, encoders -6091,-6298,0 , ultrasonic 0.0 cm, line follow run 10 s, steering 1")==nil)
assert(merged.seconds==10 && merged.speed==140 && merged.steering==1)
print("Round trip and interrupted reply tests passed")
var recovery=roundTrip()
assert(recovery.read("L,2072907,WHITE,W,W,125,155,4.4")==nil)
assert(recovery.read("L,2073309,WHITE,W,W,81,199,17.7")==nil)
assert(recovery.read("L,2073409,WHITE,W,W,80,200,25.8")=="s")
print("Recovery tests passed")
var custom=BenchLink()
assert(custom.read("# VER,0.3.0,hw_robot,Dec 13 2026 16:30:53,TIME100+TURN  (from BT, t=12 ms)")=="p")
assert(custom.read("# speed PWM 140, encoders 1,2,3 , line follow run 3.0 s, steering 1")==nil)
assert(custom.ready && custom.seconds==3 && custom.custom && custom.canTurn)
assert(!custom.begin("time:4") && !custom.begin("time:201"))
assert(custom.begin("time:75") && custom.durationFrame=="@KRP" && !custom.begin("g"))
assert(custom.read("# duration ms 7500  (from BT, t=144798 ms)")==nil)
assert(custom.seconds==7.5 && custom.ready)
var mismatch=custom
assert(mismatch.begin("time:80"))
assert(mismatch.read("# duration ms 5000  (from BT, t=12 ms)")==nil && !mismatch.begin("g"))
for n in 5...200 {
    assert(custom.begin("time:"+String(n)))
    assert(custom.read("# duration ms "+String(n*100)+"  (from BT, t=12 ms)")==nil && custom.durationOK)
}
print("All 196 custom times passed")
for source in ["USB","BT"] {
    for tenth in 5...200 {
        var old=BenchLink()
        old.source=source
        assert(old.read("# VER,0.3.0,hw_robot,Dec 11 2026 16:30:53  (from \(source), t=0 ms)")=="h")
        assert(old.read("# E,t,pwm1")=="p")
        _=old.read("# speed PWM 140, encoders 1,2,3 , line follow run 3 s, steering 1")
        assert(old.begin("time:\(tenth)"))
        for preset in [5,10,20,3] {
            if old.read("# line following run time \(preset) s  (from \(source), t=12 ms)")==nil {break}
        }
        assert(old.runSeconds==Double(tenth)/10 && old.seconds>=old.runSeconds && old.begin("g"))
        var board=BenchLink()
        board.source=source
        assert(board.read("# VER,0.3.0,hw_robot,Dec 13 2026 16:30:53,TIME100+TURN  (from \(source), t=12 ms)")=="p")
        _=board.read("# speed PWM 140, encoders 1,2,3 , line follow run 3 s, steering 1")
        assert(board.begin("time:\(tenth)"))
        _=board.read("# duration ms \(tenth*100)  (from \(source), t=12 ms)")
        assert(board.seconds==Double(tenth)/10 && !board.hostTimed && board.begin("g"))
    }
}
print("USB and Bluetooth, old and new timing passed")
