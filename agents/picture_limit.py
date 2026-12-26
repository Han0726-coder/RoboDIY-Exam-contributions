"""Inside the agent's container, between Kimi Code and a service that takes only a few pictures in one request (Amazon
Bedrock: three for Mistral Large 3). Kimi Code sends every picture of the conversation again in each step, so without this
a run ends with the fourth picture. The newest pictures stay in the request; a line of text takes the place of the older
ones and says how to see them again. Nothing else is changed. Started by kimi_code_agent.py:

  python3 picture_limit.py <pictures> <service URL> <port>"""
import http.client
import http.server
import json
import socket
import struct
import sys
import urllib.error
import urllib.request


def trim(body, keep):
    """the request with its `keep` newest pictures, and how many were taken out"""
    note = {"type": "text", "text": f"[An older picture was here. You can hold only the {keep} newest pictures: open the file again to see it.]"}
    n = 0
    for m in reversed(body.get("messages") or []):
        parts = m.get("content")
        for i in range(len(parts) - 1, -1, -1) if isinstance(parts, list) else ():
            if isinstance(parts[i], dict) and parts[i].get("type") == "image_url":
                n += 1
                if n > keep:
                    parts[i] = dict(note)
    return body, max(0, n - keep)


class Forward(http.server.BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def answer(self, code, headers, chunks):
        self.begun = True; self.send_response(code)
        for k in ("Content-Type", "Retry-After", "x-amzn-RequestId", "x-amzn-ErrorType"):
            if headers.get(k):
                self.send_header(k, headers[k])
        self.send_header("Connection", "close"); self.end_headers()
        while True:
            try:
                c = next(chunks, b"")
            except (OSError, http.client.HTTPException) as e:          # the service broke off in the middle: no clean end, or the cut answer would pass for a whole one
                print(f"{self.path}: broken off: {type(e).__name__}: {e}", flush=True)
                self.connection.setsockopt(socket.SOL_SOCKET, socket.SO_LINGER, struct.pack("ii", 1, 0)); self.connection.close(); self.close_connection = True
                return
            if not c:
                return
            self.wfile.write(c); self.wfile.flush()

    def do_POST(self):
        data = self.rfile.read(int(self.headers.get("Content-Length") or 0))
        try:
            body, out = trim(json.loads(data), KEEP); data = json.dumps(body).encode()
            if out:
                print(f"{self.path}: {out} older pictures taken out", flush=True)
        except ValueError:
            pass
        head = {k: v for k, v in self.headers.items() if k.lower() in ("authorization", "content-type", "accept", "user-agent")}
        try:
            with urllib.request.urlopen(urllib.request.Request(TO + self.path, data, head), timeout=1200) as r:
                self.answer(r.status, r.headers, iter(lambda: r.read1(65536), b""))
        except urllib.error.HTTPError as e:
            self.answer(e.code, e.headers, iter([e.read()]))
        except (OSError, http.client.HTTPException) as e:
            if getattr(self, "begun", False):
                return                                                 # Kimi Code has hung up
            print(f"{self.path}: {type(e).__name__}: {e}", flush=True)
            self.answer(502, {"Content-Type": "application/json"}, iter([json.dumps({"message": f"{type(e).__name__}: {e}"}).encode()]))


if __name__ == "__main__":
    KEEP, TO, PORT = int(sys.argv[1]), sys.argv[2].rstrip("/"), int(sys.argv[3])
    http.server.ThreadingHTTPServer(("127.0.0.1", PORT), Forward).serve_forever()
