"""Browser check of the built site: python web/build.py && python web/tests/e2e.py [screenshot_dir]"""

import functools
import http.server
import os
import sys
import threading
import time

from playwright.sync_api import sync_playwright

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SHOTS = sys.argv[1] if len(sys.argv) > 1 else None


class Quiet(http.server.SimpleHTTPRequestHandler):
    def log_message(self, *a):
        pass


def serve():
    handler = functools.partial(Quiet, directory=os.path.join(ROOT, "site"))
    srv = http.server.ThreadingHTTPServer(("127.0.0.1", 0), handler)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    return "http://127.0.0.1:%d/" % srv.server_address[1]


def shot(page, name):
    if SHOTS:
        page.screenshot(path=os.path.join(SHOTS, name + ".png"), full_page=True)


def click_node(page, r, c, rows=3, cols=3):
    box = page.locator("#drive-canvas").bounding_box()
    k = box["width"] / ((cols - 1) * 30 + 33)
    page.mouse.click(box["x"] + (c * 30 + 16.5) * k, box["y"] + (r * 30 + 16.5) * k)


def check(name, cond):
    print(("PASS " if cond else "FAIL ") + name)
    if not cond:
        check.failed += 1


check.failed = 0


def main():
    url = serve()
    with sync_playwright() as p:
        browser = p.chromium.launch()
        errors = []
        page = browser.new_page(viewport={"width": 1280, "height": 900})
        page.on("pageerror", lambda e: errors.append(str(e)))
        page.on("console", lambda m: m.type == "error" and errors.append(m.text))
        t0 = time.time()
        page.goto(url)
        page.wait_for_function("document.querySelector('#d-time').textContent !== ''")
        time.sleep(0.6)
        check("robot moves before Python is ready or right after", page.text_content("#d-time") != "0.0 s")
        page.wait_for_function("document.querySelector('#engine').textContent.startsWith('Python running')", timeout=60000)
        print("     Python ready after %.1f s (local server)" % (time.time() - t0))
        time.sleep(3)
        shot(page, "1-drive")

        click_node(page, 0, 0)
        time.sleep(0.5)                   # the notice must survive redraws
        check("click on start is refused", page.text_content("#d-note") == "The robot starts there.")
        click_node(page, 2, 2)            # box on the goal
        page.select_option("#d-speed", "4")
        page.wait_for_function("document.querySelector('#d-msg').textContent.startsWith('No path')", timeout=30000)
        check("box on goal ends in 'no path'", True)
        page.select_option("#d-rows", "5")
        page.select_option("#d-cols", "5")
        page.click("#d-random")
        page.wait_for_function("document.querySelector('#d-time').textContent !== ''")
        time.sleep(1)
        shot(page, "2-drive-5x5")

        page.click("nav button[data-tab=compare]")
        page.wait_for_function("document.querySelector('#c-summary').textContent.startsWith('17 of 17')", timeout=30000)
        check("17 of 17 runs match", True)
        page.wait_for_function("document.querySelectorAll('#c-rows tr').length === 11")
        time.sleep(3)
        check("current action is highlighted", page.locator("#c-rows tr.now").count() == 1)
        shot(page, "3-compare")

        # measured from video
        page.wait_for_function("document.querySelectorAll('#v-rows tr').length === 19", timeout=15000)
        check("video table lists 19 runs", True)
        check("video summary is in cm", " cm RMS" in page.text_content("#v-summary"))
        page.select_option("#c-run", "M3_box_1_0_box_1_2_t2")
        page.wait_for_function("document.querySelector('#v-note').textContent.includes('M3')", timeout=15000)
        check("picking a run shows its measured path", "cross-track" in page.text_content("#v-note"))
        page.locator("#v-rows tr[data-id=T4_turns_t1] button").click()
        check("a test run without a mission log can be picked", "T4" in page.text_content("#v-note"))
        page.select_option("#c-run", "runA_box_1_0")
        page.wait_for_function("document.querySelector('#v-note').textContent.includes('No video')", timeout=15000)
        check("a run without video says so", True)
        page.wait_for_function("[...document.querySelectorAll('#v-figs img')].every(i => i.complete && i.naturalWidth > 0)", timeout=15000)
        check("result figures load", page.locator("#v-figs img").count() == 4)
        page.select_option("#c-run", "M3_box_1_0_box_1_2_t2")
        time.sleep(4)
        shot(page, "3b-compare-video")

        page.click("nav button[data-tab=fleet]")
        page.wait_for_function("document.querySelector('#f-time').textContent !== ''", timeout=30000)
        time.sleep(6)
        check("fleet lists 4 robots", page.locator("#f-robots li").count() == 4)
        shot(page, "4-fleet")
        page.select_option("#f-name", "crossing")
        page.select_option("#f-speed", "8")
        page.wait_for_function("document.querySelector('#f-result').textContent.includes('collisions')", timeout=30000)
        check("crossing finishes without collisions", "0 collisions" in page.text_content("#f-result"))
        check("no script errors", not errors)
        if errors:
            print("     ", errors[:5])

        phone = browser.new_page(viewport={"width": 390, "height": 780}, device_scale_factor=2, color_scheme="dark")
        for tab in ("drive", "compare", "fleet"):
            phone.goto(url + "#" + tab)
            phone.wait_for_function("document.querySelector('#engine').textContent.startsWith('Python running')", timeout=60000)
            time.sleep(2.5)
            wide = phone.evaluate("document.documentElement.scrollWidth")
            check("phone %s has no sideways scroll (%d px)" % (tab, wide), wide <= 390)
            shot(phone, "5-phone-" + tab)

        broken = browser.new_page()
        broken.route("**/pyodide/**", lambda route: route.abort())
        broken.goto(url)
        broken.wait_for_function("document.querySelector('#engine').textContent.startsWith('Python could not load')", timeout=30000)
        time.sleep(1)
        check("recorded run still plays without Python", broken.text_content("#d-time") not in ("", "0.0 s"))
        browser.close()
    print("%d failed" % check.failed)
    sys.exit(1 if check.failed else 0)


if __name__ == "__main__":
    main()
