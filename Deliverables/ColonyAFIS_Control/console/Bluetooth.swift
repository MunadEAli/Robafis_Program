import Cocoa
import CoreBluetooth

// Main queue only. A fresh instance is created for every explicit connection.
final class Bluetooth: NSObject, CBCentralManagerDelegate, CBPeripheralDelegate {
    static let target="Makeblock_LE703E97931507"
    let service=CBUUID(string:"FFE1"), rx=CBUUID(string:"FFE2"), tx=CBUUID(string:"FFE3")
    var central:CBCentralManager?, robot:CBPeripheral?, writer:CBCharacteristic?
    var bench=BenchLink(), timer:Timer?, file:FileHandle?, lockFD:Int32 = -1
    var closed=false, connected=false
    var watchdog:Timer?
    var emit:([String:Any])->Void = {_ in}
    var usbProcess:Process?, input=Pipe(), output=Pipe(), hostStop:Timer?
    var usb:Bool {bench.source=="USB"}
    func openUSB() {
        let child=Process()
        child.executableURL=FileManager.default.homeDirectoryForCurrentUser.appendingPathComponent("miniconda3/envs/ROBAFIS/bin/python")
        child.arguments=["-B","-u","console/serial_link.py"]
        child.currentDirectoryURL=base
        child.standardInput=input;child.standardOutput=output
        usbProcess=child
        do {try child.run()} catch {end(error.localizedDescription);return}
        let reader=output.fileHandleForReading
        DispatchQueue.global().async { [weak self] in
            while true {
                let bytes=reader.availableData
                if bytes.isEmpty {break}
                DispatchQueue.main.async {self?.consume(bytes)}
            }
            DispatchQueue.main.async {self?.end("USB disconnected.")}
        }
    }
    func start(usb:Bool=false) {
        bench.source=usb ? "USB" : "BT"
        let folder=base.appendingPathComponent("reports/console")
        do {
            try FileManager.default.createDirectory(at:folder,withIntermediateDirectories:true)
            lockFD=open(folder.appendingPathComponent("session.lock").path,O_CREAT|O_RDWR,0o600)
            guard lockFD >= 0, flock(lockFD,LOCK_EX|LOCK_NB)==0 else {end("Another console session is active.");return}
            let url=folder.appendingPathComponent((usb ? "USB-" : "BLE-")+ISO8601DateFormatter().string(from:Date()).replacingOccurrences(of:":",with:"-")+".log")
            try Data().write(to:url,options:.withoutOverwriting)
            file=try FileHandle(forWritingTo:url)
            report(usb ? "Opening USB" : "Scanning", "Saving "+url.lastPathComponent)
        } catch {end("Could not open session log. "+error.localizedDescription);return}
        if usb {openUSB()} else {central=CBCentralManager(delegate:self,queue:nil)}
        watch(20)
    }
    func report(_ phase:String?=nil,_ line:String="") {
        if let phase {bench.phase=phase}
        if !line.isEmpty {
            do {try file?.write(contentsOf:Data((line+"\n").utf8))}
            catch {file=nil; emit(["warning":"Session log write failed."])}
        }
        var state=bench.state
        state["line"]=line; state["connected"]=connected; state["closed"]=closed
        emit(state)
    }
    func end(_ reason:String) {
        guard !closed else {return}
        hostStop?.invalidate()
        try? input.fileHandleForWriting.close()
        if let child=usbProcess, child.isRunning {child.terminate()}
        closed=true; connected=false; timer?.invalidate(); watchdog?.invalidate()
        if central?.state == .poweredOn {central?.stopScan()}
        if let robot {robot.delegate=nil;central?.cancelPeripheralConnection(robot)}
        central?.delegate=nil
        let warning=bench.motion.isEmpty ? reason : "Stop unconfirmed. Cut motor power now. "+reason
        report("Disconnected",warning)
        try? file?.close()
        if lockFD>=0 {close(lockFD);lockFD = -1}
    }
    func watch(_ seconds:Double) {
        timer?.invalidate()
        timer=Timer.scheduledTimer(withTimeInterval:seconds,repeats:false){[weak self] _ in
            guard let self, !self.closed else {return}
            // Help is a long burst. A missing tail must not prevent ordinary g on older firmware.
            if self.bench.waiting=="h" {
                self.bench.waiting="p"
                self.write("p")
                return
            }
            if !self.bench.motion.isEmpty && self.bench.waiting != "s" {self.command("s");return}
            if self.bench.waiting=="s" {self.end("No stop acknowledgement. Check motor power.");return}
            self.end("No response. Close other robot clients and reconnect.")
        }
    }
    func command(_ key:String) {
        guard connected, !closed else {return}
        if key=="g" || key=="G" || key=="round" {
            var probe=bench
            guard probe.begin(key) else {return}
            let a=NSAlert()
            a.messageText="Start the physical robot?"
            a.informativeText="\(usb ? "MegaPi USB" : Self.target) · \(bench.runSeconds) s · PWM \(bench.speed) · steering \(bench.steering)\n"+(key=="round" ? "Turn 180°, then follow back for the same duration. Two driving legs plus the turn." : key=="G" ? "Turn back to the stripe after the timed run." : "Follow the stripe and stop.")+"\n\nConfirm wiring, left eye black, right eye white, rack stowed and path clear. Keep the power switch within reach. Connection loss cannot guarantee a stop."
            if bench.hostTimed {
                a.informativeText += "\n\nMac requests stop at \(bench.runSeconds) s. A delayed or lost command can let the board run for \(bench.seconds) s. Allow space for that full time."
            }
            a.addButton(withTitle:"Cancel"); a.addButton(withTitle:"Start robot")
            guard a.runModal() == .alertSecondButtonReturn, connected, !closed else {return}
        }
        guard bench.begin(key) else {return}
        write(key.hasPrefix("time:") ? (bench.custom ? bench.durationFrame : "t") : key=="round" ? "G" : key)
    }
    func monitorSamples() {
        watchdog?.invalidate()
        watchdog=Timer.scheduledTimer(withTimeInterval:2.0,repeats:false){[weak self] _ in
            guard let self, self.connected, !self.bench.motion.isEmpty, self.bench.waiting != "s" else {return}
            self.report(nil,"No line samples for two seconds. Requesting stop.")
            self.command("s")
        }
    }
    func write(_ key:String) {
        guard !closed, connected else {return}
        let bytes=Data((key+"\n").utf8)
        if usb {
            do {try input.fileHandleForWriting.write(contentsOf:bytes)}
            catch {end("USB write failed.");return}
        } else {
            guard let robot, let writer else {return}
            let mode:CBCharacteristicWriteType=writer.properties.contains(.writeWithoutResponse) ? .withoutResponse : .withResponse
            robot.writeValue(bytes,for:writer,type:mode)
        }
        if key=="s" {hostStop?.invalidate()}
        if key=="g" && bench.hostTimed {
            hostStop?.invalidate()
            let deadline=Timer(timeInterval:bench.runSeconds,repeats:false){[weak self] _ in
                guard let self, self.connected, self.bench.motion=="g" else {return}
                self.report(nil,"# Mac timer · stop requested")
                self.command("s")
            }
            hostStop=deadline
            RunLoop.main.add(deadline,forMode:.common)
        }
        if key=="g" || key=="G" {monitorSamples()}
        if key=="s" {watchdog?.invalidate()}
        if key=="G" && bench.motion=="round" {report(nil,"# Round trip selected")}
        report(nil,"> "+key)
        watch(key=="s" ? 3 : bench.motion.isEmpty ? 7 : Double(bench.seconds)+8)
    }
    func centralManagerDidUpdateState(_ central:CBCentralManager) {
        switch central.state {
        case .poweredOn:central.scanForPeripherals(withServices:nil)
        case .unauthorized:end("Allow ColonyAFIS in macOS Privacy & Security → Bluetooth.")
        case .unknown:break
        default:end("Bluetooth unavailable. Check macOS Bluetooth settings.")
        }
    }
    func centralManager(_ central:CBCentralManager,didDiscover p:CBPeripheral,advertisementData:[String:Any],rssi RSSI:NSNumber) {
        let name=advertisementData[CBAdvertisementDataLocalNameKey] as? String ?? p.name
        guard !closed, robot==nil, name==Self.target else {return}
        central.stopScan();robot=p;p.delegate=self;report("Connecting",Self.target);central.connect(p)
    }
    func centralManager(_ central:CBCentralManager,didConnect p:CBPeripheral){p.discoverServices([service])}
    func centralManager(_ central:CBCentralManager,didFailToConnect p:CBPeripheral,error:Error?){end("Connection failed.")}
    func centralManager(_ central:CBCentralManager,didDisconnectPeripheral p:CBPeripheral,error:Error?){end("Bluetooth disconnected.")}
    func peripheral(_ p:CBPeripheral,didDiscoverServices error:Error?) {
        guard let s=p.services?.first(where:{$0.uuid==service}) else {end("Makeblock service missing.");return}
        p.discoverCharacteristics([rx,tx],for:s)
    }
    func peripheral(_ p:CBPeripheral,didDiscoverCharacteristicsFor s:CBService,error:Error?) {
        writer=s.characteristics?.first(where:{$0.uuid==tx})
        guard writer != nil, let reader=s.characteristics?.first(where:{$0.uuid==rx}) else {end("Serial interface missing.");return}
        p.setNotifyValue(true,for:reader)
    }
    func peripheral(_ p:CBPeripheral,didUpdateNotificationStateFor ch:CBCharacteristic,error:Error?) {
        guard ch.isNotifying else {end("Notifications unavailable.");return}
        connected=true;bench.phase="Checking firmware";write("v")
    }
    func peripheral(_ p:CBPeripheral,didWriteValueFor ch:CBCharacteristic,error:Error?) {
        if let error {end(error.localizedDescription)}
    }
    func peripheral(_ p:CBPeripheral,didUpdateValueFor ch:CBCharacteristic,error:Error?) {
        guard !closed, let bytes=ch.value, error==nil else {end("Bluetooth read failed.");return}
        consume(bytes)
    }
    func consume(_ bytes:Data) {
        guard !closed else {return}
        for line in bench.lines(bytes) {
            if usb && line.hasPrefix("USB_ERROR ") {end(line);return}
            if usb && !connected {
                if line=="USB_READY" {connected=true;bench.phase="Checking firmware";write("v")}
                continue
            }
            let round=bench.motion=="round"
            let next=bench.read(line)
            report(nil,line)
            if bench.ready {hostStop?.invalidate();timer?.invalidate(); watchdog?.invalidate()}
            if !bench.motion.isEmpty && line.hasPrefix("L,") {monitorSamples()}
            // A G turn is silent after the R summary and has its own bounded timer.
            if line.hasPrefix("R,") || line.hasPrefix("# timed run complete") {watchdog?.invalidate()}
            if round && bench.ready && line.hasPrefix("# turn") {
                report(nil,"# Return cancelled · turn or stripe unconfirmed")
            }
            if let next {
                if next=="s" {
                    if line.hasPrefix("L,") {report(nil,"# Recovery stop · white for 400 ms and turning over 20°")}
                    command("s")
                } else {
                    if next=="g" {report(nil,"# Return leg started")}
                    write(next)
                }
            }
        }
    }
}
