import Cocoa
import WebKit

let app = NSApplication.shared
let base = Bundle.main.bundleURL.deletingLastPathComponent()
let test = CommandLine.arguments.contains("--preview-only")
class Desk: NSObject, NSApplicationDelegate, WKScriptMessageHandler, WKNavigationDelegate, NSWindowDelegate {
    var window:NSWindow!
    var view:WKWebView!
    var worker = Process()
    let send = Pipe(), receive = Pipe()
    var showRadio=CommandLine.arguments.contains("--bluetooth")
    var active=false
    var radio:Bluetooth?
    func bluetooth(_ key:String) {
        if key=="connect" || key=="usb" {
            guard radio==nil, !active, worker.isRunning else {return}
            let device=Bluetooth()
            radio=device
            device.emit={ [weak self] event in
                guard let self,let raw=try? JSONSerialization.data(withJSONObject:event) else {return}
                self.view.evaluateJavaScript("bleReceive('\(raw.base64EncodedString())')",completionHandler:nil)
                if event["closed"] as? Bool == true {self.radio=nil}
            }
            device.start(usb:key=="usb")
        } else if key=="disconnect" {
            if radio?.bench.motion.isEmpty==true {radio?.end("Disconnected by operator.")}
        } else {radio?.command(key)}
    }
    func webViewWebContentProcessDidTerminate(_ webView:WKWebView) {
        if let radio, !radio.bench.motion.isEmpty {radio.command("s")}
        let alert=NSAlert()
        alert.messageText="Console unavailable. Check motor power and reopen the app."
        alert.runModal()
    }
    func applicationDidFinishLaunching(_ notification:Notification) {
        let c=WKWebViewConfiguration()
        c.userContentController.add(self,name:"desk")
        view=WKWebView(frame:.zero,configuration:c)
        view.navigationDelegate=self
        let size=NSScreen.main!.visibleFrame.size
        window=NSWindow(contentRect:NSMakeRect(0,0,min(1220,size.width-24),min(830,size.height-50)),styleMask:[.titled,.resizable,.closable,.miniaturizable],backing:.buffered,defer:false)
        window.title="ColonyAFIS   /   Robot console"
        window.contentMinSize=NSMakeSize(880,620)
        window.contentView=view
        window.delegate=self
        window.center()
        window.makeKeyAndOrderFront(nil)
        app.activate(ignoringOtherApps:true)
        worker.executableURL=FileManager.default.homeDirectoryForCurrentUser.appendingPathComponent("miniconda3/envs/ROBAFIS/bin/python")
        worker.arguments=["-B","-u","console/desk.py"]
        worker.currentDirectoryURL=base
        worker.standardInput=send
        worker.standardOutput=receive
        do {try worker.run()} catch { NSAlert(error:error).runModal();app.terminate(nil);return }
        DispatchQueue.global().async {
            var buffer=Data()
            while true {
                let chunk=self.receive.fileHandleForReading.availableData
                if chunk.isEmpty {break}
                buffer.append(chunk)
                while let i=buffer.firstIndex(of:10) {
                    let msg=buffer[..<i].base64EncodedString()
                    buffer.removeSubrange(...i)
                    DispatchQueue.main.async {
                        self.view.evaluateJavaScript("receive64('\(msg)')",completionHandler:nil)
                        if let raw=Data(base64Encoded:msg),let event=try? JSONSerialization.jsonObject(with:raw) as? [String:Any],let running=event["running"] as? Bool {self.active=running}
                    }
                }
            }
            DispatchQueue.main.async {
                if self.window.isVisible {
                    if let radio=self.radio, !radio.bench.motion.isEmpty {radio.command("s")}
                    self.active=false
                    self.view.evaluateJavaScript("document.body.innerText='Console disconnected. Check motor power and reopen the app.'")
                }
            }
        }
        let root=base.appendingPathComponent("console")
        view.loadFileURL(root.appendingPathComponent("index.html"),allowingReadAccessTo:root)
    }
    func webView(_ webView:WKWebView,decidePolicyFor action:WKNavigationAction,decisionHandler:@escaping(WKNavigationActionPolicy)->Void){
        decisionHandler(action.request.url?.standardizedFileURL==base.appendingPathComponent("console/index.html").standardizedFileURL ? .allow : .cancel)
    }
    func userContentController(_ controller:WKUserContentController,didReceive message:WKScriptMessage){
        guard message.frameInfo.isMainFrame,let data=message.body as? [String:Any],let cmd=data["cmd"] as? String else{return}
        if cmd=="init" && showRadio {
            showRadio=false
            view.evaluateJavaScript("window.openRadioOnReady=true",completionHandler:nil)
        }
        if test && cmd=="init" {
            DispatchQueue.main.asyncAfter(deadline:.now()+2){
                self.view.evaluateJavaScript("window.webkit.messageHandlers.desk.postMessage({cmd:'preview'})")
            }
        }
        if test && cmd=="preview" {
            view.takeSnapshot(with:nil){image,_ in
                if let t=image?.tiffRepresentation,let rep=NSBitmapImageRep(data:t){
                    try? rep.representation(using:.png,properties:[:])?.write(to:base.appendingPathComponent("preview.png"))
                }
                app.terminate(nil)
            }
            return
        }
        if test && cmd != "init" && cmd != "history" && cmd != "replay" {return}
        if cmd=="ble",let key=data["key"] as? String {bluetooth(key);return}
        if cmd=="start" {guard radio==nil else {return};active=true}
        if worker.isRunning, var json=try? JSONSerialization.data(withJSONObject:data) {
            json.append(10)
            try? send.fileHandleForWriting.write(contentsOf:json)
        }
    }
    func canClose()->Bool {
        if !active && (radio?.bench.motion.isEmpty ?? true) {return true}
        let a=NSAlert()
        a.messageText="Stop the active session first"
        a.informativeText="Use Stop and wait for the session to finish before closing."
        a.runModal(); return false
    }
    func windowShouldClose(_ sender:NSWindow)->Bool {canClose()}
    func applicationShouldTerminate(_ sender:NSApplication)->NSApplication.TerminateReply {canClose() ? .terminateNow : .terminateCancel}
    func applicationShouldTerminateAfterLastWindowClosed(_ sender:NSApplication)->Bool {true}
    func applicationWillTerminate(_ n:Notification){radio?.end("Closed");try? send.fileHandleForWriting.close()}
}
let delegate=Desk()
app.delegate=delegate
app.setActivationPolicy(.regular)
let menu=NSMenu()
for (title, items) in [("ColonyAFIS",[("Quit ColonyAFIS","terminate:","q")]),("Edit",[("Undo","undo:","z"),("Cut","cut:","x"),("Copy","copy:","c"),("Paste","paste:","v"),("Select All","selectAll:","a")])]{
    let sub=NSMenu(title:title)
    for (name,sel,k) in items {sub.addItem(withTitle:name,action:NSSelectorFromString(sel),keyEquivalent:k)}
    menu.addItem(withTitle:title,action:nil,keyEquivalent:"").submenu=sub
}
app.mainMenu=menu
app.run()
