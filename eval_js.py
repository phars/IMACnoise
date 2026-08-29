import subprocess
import time
import urllib.request
import json
import asyncio
import os
import websockets

async def main():
    chrome_proc = subprocess.Popen([
        r"C:\Program Files\Google\Chrome\Application\chrome.exe",
        "--headless",
        "--remote-debugging-port=9222",
        "--disable-gpu",
        "about:blank"
    ])
    await asyncio.sleep(1.5)

    try:
        targets_json = urllib.request.urlopen("http://localhost:9222/json").read()
        targets = json.loads(targets_json)
        ws_url = targets[0]["webSocketDebuggerUrl"]

        async with websockets.connect(ws_url) as ws:
            await ws.send(json.dumps({"id": 1, "method": "Runtime.enable"}))
            await ws.send(json.dumps({"id": 2, "method": "Page.enable"}))

            for test_file in ["index_test.html", "admin_test.html"]:
                print(f"\n================ Testing {test_file} ================")
                url = f"file:///D:/python/IMACnoise/{test_file}"
                await ws.send(json.dumps({"id": 10, "method": "Page.navigate", "params": {"url": url}}))
                await asyncio.sleep(1.0)

                # Test showTab('pilots')
                await ws.send(json.dumps({
                    "id": 11,
                    "method": "Runtime.evaluate",
                    "params": {"expression": "showTab('pilots')", "returnByValue": True}
                }))
                msg = await ws.recv()
                print(f"showTab('pilots') result:", msg)

                # Test check active elements
                await ws.send(json.dumps({
                    "id": 12,
                    "method": "Runtime.evaluate",
                    "params": {
                        "expression": "({ activeContent: document.querySelector('.content.active')?.id, activeTab: document.querySelector('.tab.active')?.innerText })",
                        "returnByValue": True
                    }
                }))
                msg = await ws.recv()
                print("Active elements after showTab('pilots'):", msg)

                # Test showTab('history')
                await ws.send(json.dumps({
                    "id": 13,
                    "method": "Runtime.evaluate",
                    "params": {"expression": "showTab('history')", "returnByValue": True}
                }))
                msg = await ws.recv()
                print("showTab('history') result:", msg)

    except Exception as e:
        print("Error:", e)
    finally:
        chrome_proc.terminate()

asyncio.run(main())
