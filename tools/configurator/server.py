#!/usr/bin/env python3
"""Local web configurator for the GNSS ESP32-S3 PlatformIO project."""
from __future__ import annotations
import argparse, ipaddress, json, os, re, shutil, subprocess, sys, urllib.error, urllib.parse, urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

HERE=Path(__file__).resolve().parent
DEFAULT_ROOT=HERE.parents[1]
PAGE=HERE/"index.html"
CONFIG_FILE=Path.home()/".gnss-esp32s3-configurator.json"
DEVICE_GET={"/firmware/info","/coords","/uart","/imu","/ai/status","/network/status","/maps","/satellites","/ubx/status","/ai/profile","/ai/dataset","/ai/situation-log"}
DEVICE_POST={"/settings/fix-timeout","/uart/baud","/ai/logging","/ai/situation-logging","/ai/report-interval","/ai/reset","/ai/reference/clear","/network/timezone","/system/reboot","/imu/calibrate","/imu/reset","/display/test"}
DEVICE_POST_BODY={"/network/config","/ai/reference"}
MAX_BODY=1024*1024

def pio_command():
    exe=shutil.which("pio") or shutil.which("platformio")
    return [exe] if exe else [sys.executable,"-m","platformio"]

def environments(root):
    ini=root/"platformio.ini"
    if not ini.exists(): return []
    return re.findall(r"(?m)^\s*\[env:([A-Za-z0-9_.-]+)\]\s*$",ini.read_text(encoding="utf-8",errors="replace"))

def serial_ports():
    ports=[]
    try:
        from serial.tools import list_ports
        for p in list_ports.comports():
            ports.append({"device":p.device,"description":p.description or p.device,"vid":p.vid,"pid":p.pid})
    except Exception:
        if os.name=="nt": ports=[{"device":f"COM{i}","description":f"Serial port COM{i}"} for i in range(1,21)]
        else:
            for pattern in ("/dev/ttyUSB*","/dev/ttyACM*","/dev/tty.usb*"):
                import glob
                ports.extend({"device":p,"description":p} for p in glob.glob(pattern))
    return ports

def load_config():
    try:
        v=json.loads(CONFIG_FILE.read_text(encoding="utf-8")); return v if isinstance(v,dict) else {}
    except (OSError,ValueError): return {}

class Handler(BaseHTTPRequestHandler):
    project_root=DEFAULT_ROOT
    def log_message(self,fmt,*args): print("[configurator] "+fmt%args)
    def send_json(self,status,value):
        raw=json.dumps(value,ensure_ascii=False).encode()
        self.send_response(status); self.send_header("Content-Type","application/json; charset=utf-8")
        self.send_header("Content-Length",str(len(raw))); self.send_header("Cache-Control","no-store")
        self.end_headers(); self.wfile.write(raw)
    def read_json(self):
        n=int(self.headers.get("Content-Length","0"))
        if n<0 or n>MAX_BODY: raise ValueError("Размер запроса превышает лимит")
        v=json.loads((self.rfile.read(n) if n else b"{}").decode("utf-8"))
        if not isinstance(v,dict): raise ValueError("Ожидается JSON-объект")
        return v
    def do_GET(self):
        u=urllib.parse.urlsplit(self.path)
        if u.path=="/":
            raw=PAGE.read_bytes(); self.send_response(200); self.send_header("Content-Type","text/html; charset=utf-8")
            self.send_header("Content-Length",str(len(raw))); self.end_headers(); self.wfile.write(raw); return
        if u.path=="/api/status":
            try:
                p=subprocess.run(pio_command()+["--version"],cwd=self.project_root,capture_output=True,text=True,timeout=8)
                ok=p.returncode==0; version=(p.stdout or p.stderr).strip()
            except Exception as e: ok=False; version=str(e)
            self.send_json(200,{"project":self.project_root.name,"project_root":str(self.project_root),
                "platformio":ok,"platformio_version":version,"environments":environments(self.project_root),
                "ports":serial_ports(),"config":load_config()}); return
        if u.path=="/api/ports": self.send_json(200,{"ports":serial_ports()}); return
        if u.path=="/api/build-artifact":
            q=urllib.parse.parse_qs(u.query); env=q.get("environment",["esp32s3"])[0]
            if env not in environments(self.project_root): self.send_json(400,{"error":"Unknown environment"}); return
            f=self.project_root/".pio"/"build"/env/"firmware.bin"
            if not f.is_file(): self.send_json(404,{"error":"Сначала успешно соберите прошивку"}); return
            raw=f.read_bytes(); self.send_response(200); self.send_header("Content-Type","application/octet-stream")
            self.send_header("Content-Disposition",'attachment; filename="firmware.bin"')
            self.send_header("Content-Length",str(len(raw))); self.end_headers(); self.wfile.write(raw); return
        self.send_json(404,{"error":"Not found"})
    def do_POST(self):
        u=urllib.parse.urlsplit(self.path)
        try: payload=self.read_json()
        except Exception as e: self.send_json(400,{"error":str(e)}); return
        if u.path=="/api/config":
            CONFIG_FILE.write_text(json.dumps(payload,ensure_ascii=False,indent=2),encoding="utf-8")
            self.send_json(200,{"ok":True}); return
        if u.path in ("/api/build","/api/upload"):
            env=str(payload.get("environment","esp32s3"))
            if env not in environments(self.project_root): self.send_json(400,{"error":"Неизвестное PlatformIO окружение"}); return
            cmd=pio_command()+["run","-e",env]
            if u.path=="/api/upload":
                port=str(payload.get("port","")).strip()
                if not port or len(port)>128 or any(c in port for c in "\r\n"):
                    self.send_json(400,{"error":"Выберите последовательный порт"}); return
                cmd += ["-t","upload","--upload-port",port]
            try:
                p=subprocess.run(cmd,cwd=self.project_root,capture_output=True,text=True,timeout=1200)
                output=((p.stdout or "")+(p.stderr or ""))[-60000:]
                self.send_json(200 if p.returncode==0 else 422,{"ok":p.returncode==0,"returncode":p.returncode,
                    "command":cmd,"output":output,"firmware":str(self.project_root/".pio"/"build"/env/"firmware.bin")})
            except subprocess.TimeoutExpired as e:
                out=(e.stdout or "")+(e.stderr or "")
                if isinstance(out,bytes): out=out.decode("utf-8","replace")
                self.send_json(408,{"ok":False,"error":"Операция превысила лимит 20 минут","output":out[-60000:]})
            except Exception as e: self.send_json(500,{"ok":False,"error":str(e)})
            return
        if u.path=="/api/device/proxy": self.proxy_device(payload); return
        self.send_json(404,{"error":"Not found"})
    def proxy_device(self,payload):
        try:
            ip=ipaddress.ip_address(str(payload.get("ip","192.168.4.1")).strip())
            if not (ip.is_private or ip.is_link_local): raise ValueError("Разрешены только локальные IP-адреса")
        except ValueError as e: self.send_json(400,{"error":str(e)}); return
        path=str(payload.get("path","")); method=str(payload.get("method","GET")).upper()
        allowed=DEVICE_GET if method=="GET" else DEVICE_POST|DEVICE_POST_BODY
        if path not in allowed: self.send_json(403,{"error":"Endpoint устройства не разрешён прокси"}); return
        query=payload.get("query",{})
        if not isinstance(query,dict): self.send_json(400,{"error":"query должен быть объектом"}); return
        qs=urllib.parse.urlencode({str(k):str(v) for k,v in query.items()})
        url=f"http://{ip.compressed}{path}"+(f"?{qs}" if qs else "")
        body=payload.get("body"); data=None; headers={}
        if method=="POST" and body is not None:
            if isinstance(body,dict):
                data=urllib.parse.urlencode({str(k):str(v) for k,v in body.items()}).encode()
                headers["Content-Type"]="application/x-www-form-urlencoded"
            elif isinstance(body,str): data=body.encode(); headers["Content-Type"]="application/json"
            else: self.send_json(400,{"error":"Неподдерживаемый body"}); return
        try:
            with urllib.request.urlopen(urllib.request.Request(url,data=data,headers=headers,method=method),timeout=8) as r:
                raw=r.read(MAX_BODY); value=raw.decode("utf-8","replace")
                try: value=json.loads(value)
                except ValueError: value={"text":value}
                self.send_json(r.status,{"ok":True,"status":r.status,"data":value})
        except urllib.error.HTTPError as e:
            self.send_json(e.code,{"ok":False,"error":e.read(65536).decode("utf-8","replace") or str(e)})
        except Exception as e: self.send_json(502,{"ok":False,"error":str(e)})

def main():
    p=argparse.ArgumentParser(description="Local GNSS ESP32-S3 web configurator")
    p.add_argument("--project-root",default=str(DEFAULT_ROOT)); p.add_argument("--host",default="127.0.0.1"); p.add_argument("--port",type=int,default=8765)
    a=p.parse_args(); root=Path(a.project_root).expanduser().resolve()
    if not (root/"platformio.ini").is_file(): p.error(f"platformio.ini not found in {root}")
    if a.host not in ("127.0.0.1","localhost","::1"): p.error("For security, bind only to loopback")
    Handler.project_root=root; srv=ThreadingHTTPServer((a.host,a.port),Handler)
    print(f"GNSS ESP32-S3 Configurator: http://{a.host}:{a.port}\nProject: {root}\nPress Ctrl+C to stop.")
    try: srv.serve_forever()
    except KeyboardInterrupt: pass
    finally: srv.server_close()
if __name__=="__main__": main()
