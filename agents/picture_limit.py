"""Inside the agent's container, between Kimi Code and a service that takes only a few pictures in one request (Amazon
Bedrock: three for Mistral Large 3, about ten for Qwen3-VL-235B). Kimi Code sends every picture of the conversation again in
each step, so without this a run ends with the first picture too many. The newest pictures stay in the request; a line of text
takes the place of the older ones and says how to see them again. If the service still finds the request too large, it goes out
again with half the pictures.

It also asks again when a reply breaks off inside the service: now and then a reply of Mistral Large 3 on Bedrock stops after
a word or two, and only empty output follows until the token limit (4 of 223 repeats of one request). Kimi Code would end the
run there. Such a reply is thrown away and the same request sent again, up to three times; what the model did say is never
judged or changed. Nothing else is changed. Started by kimi_code_agent.py:

  python3 picture_limit.py <pictures> <service URL> <port>"""
import http.client
import http.server
import json
import socket
import struct
import sys
import time
import urllib.error
import urllib.request


EMPTY = 1500      # pieces of a stream in a row without a letter: the reply is broken, no need to wait for the token limit
TRIES = 4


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


class Reply:
    """what a chat completion has said so far, whole or as a stream of events"""

    def __init__(self, limit):
        self.limit, self.said, self.empty, self.finish, self.tokens, self.rest, self.data = limit, 0, 0, None, None, b"", b""

    def add(self, chunk):
        self.data += chunk; *lines, self.rest = (self.rest + chunk).split(b"\n")
        for line in lines:
            if line.startswith(b"data:"):
                self.read(line[5:])

    def read(self, text):
        try:
            d = json.loads(text)
        except ValueError:                                             # [DONE]
            return
        if not isinstance(d, dict):
            return
        n = 0
        for c in d.get("choices") or []:
            m = c.get("delta") or c.get("message") or {}
            calls = [(t.get("function") or {}) for t in m.get("tool_calls") or []]
            n += sum(len("".join(x.split())) for x in (m.get("content"), m.get("reasoning_content"), *(v for f in calls for v in (f.get("name"), f.get("arguments")))) if isinstance(x, str))
            self.finish = c.get("finish_reason") or self.finish
        self.tokens = (d.get("usage") or {}).get("completion_tokens") or self.tokens
        self.said += n; self.empty = 0 if n else self.empty + 1

    def broken(self):
        """empty output up to the token limit: fewer letters than tokens (ordinary text has three or four letters to a token)"""
        return self.empty >= EMPTY or self.finish in ("length", "max_tokens") and self.said < (self.tokens or self.limit or 0)


class Forward(http.server.BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def whole(self, r, limit, stream):
        """the reply, read to its end (Kimi Code gets a comment line every few seconds meanwhile), or to where it is plainly broken"""
        reply, t = Reply(limit), time.time()
        while c := r.read1(65536):
            reply.add(c)
            if reply.empty >= EMPTY:
                break
            if stream and time.time() - t > 5:
                if not getattr(self, "begun", False):
                    self.begin(r.status, r.headers)
                self.wfile.write(b": waiting\n\n"); self.wfile.flush(); t = time.time()
        if not stream:
            reply.read(reply.data)
        return reply

    def begin(self, code, headers):
        self.begun = True; self.send_response(code)
        for k in ("Content-Type", "Retry-After", "x-amzn-RequestId", "x-amzn-ErrorType"):
            if headers.get(k):
                self.send_header(k, headers[k])
        self.send_header("Connection", "close"); self.end_headers()

    def answer(self, code, headers, chunks):
        if not getattr(self, "begun", False):
            self.begin(code, headers)
        while True:
            try:
                c = next(chunks, b"")
            except (OSError, http.client.HTTPException) as e:          # the service broke off in the middle
                return self.cut(e)
            if not c:
                return
            self.wfile.write(c); self.wfile.flush()

    def cut(self, e):
        """no clean end, or the cut answer would pass for a whole one"""
        print(f"{self.path}: broken off: {type(e).__name__}: {e}", flush=True)
        self.connection.setsockopt(socket.SOL_SOCKET, socket.SO_LINGER, struct.pack("ii", 1, 0)); self.connection.close(); self.close_connection = True

    def do_POST(self):
        data = self.rfile.read(int(self.headers.get("Content-Length") or 0)); chat, body = False, {}
        try:
            body, out = trim(json.loads(data), KEEP); data = json.dumps(body).encode(); chat = "messages" in body
            if out:
                print(f"{self.path}: {out} older pictures taken out", flush=True)
        except ValueError:
            pass
        head = {k: v for k, v in self.headers.items() if k.lower() in ("authorization", "content-type", "accept", "user-agent")}
        self.send(data, chat, body, head, KEEP)

    def send(self, data, chat, body, head, keep):
        try:
            for k in range(TRIES):
                with urllib.request.urlopen(urllib.request.Request(TO + self.path, data, head), timeout=1200) as r:
                    if not chat:
                        return self.answer(r.status, r.headers, iter(lambda: r.read1(65536), b""))
                    reply = self.whole(r, body.get("max_completion_tokens") or body.get("max_tokens"), bool(body.get("stream")))
                    if not reply.broken() or k == TRIES - 1:           # the last one goes out as it is
                        return self.answer(r.status, r.headers, iter([reply.data, *iter(lambda: r.read1(65536), b"")]))
                    print(f"{self.path}: a reply broke off after {reply.said} letters (finish: {reply.finish}, tokens: {reply.tokens}): asked again", flush=True)
        except urllib.error.HTTPError as e:
            if getattr(self, "begun", False):                          # an error for a repeated request: Kimi Code has a 200 already, so it must see a cut
                return self.cut(e)
            said = e.read()
            if chat and keep > 1 and (e.code == 413 or e.code == 400 and b"exceeds the maximum allowed size" in said):
                body, out = trim(body, keep // 2)
                print(f"{self.path}: too large with {keep} pictures at most: {out} more taken out, sent again", flush=True)
                return self.send(json.dumps(body).encode(), chat, body, head, keep // 2)
            self.answer(e.code, e.headers, iter([said]))
        except (OSError, http.client.HTTPException) as e:
            if getattr(self, "begun", False):                          # the service broke off, or Kimi Code has hung up
                return self.cut(e)
            print(f"{self.path}: {type(e).__name__}: {e}", flush=True)
            self.answer(502, {"Content-Type": "application/json"}, iter([json.dumps({"message": f"{type(e).__name__}: {e}"}).encode()]))


if __name__ == "__main__":
    KEEP, TO, PORT = int(sys.argv[1]), sys.argv[2].rstrip("/"), int(sys.argv[3])
    http.server.ThreadingHTTPServer(("127.0.0.1", PORT), Forward).serve_forever()
