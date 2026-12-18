"""Record a demo of the Hangar Scan viewer replaying the newest run (headless Chrome).

    pip install playwright imageio-ffmpeg
    python tools/record_demo.py out_dir      # writes a .webm; convert with ffmpeg to mp4
"""
import asyncio, sys, time, glob, os, shutil
from playwright.async_api import async_playwright

URL = "http://localhost:8150/"
OUT = sys.argv[1] if len(sys.argv) > 1 else "vid"
PROBE = "--probe" in sys.argv
ARGS = ["--use-angle=vulkan", "--enable-gpu", "--ignore-gpu-blocklist", "--enable-features=Vulkan",
        "--use-gl=angle"]

async def fps(page):
    return await page.evaluate("""() => new Promise(r => { let n = 0; const t0 = performance.now();
        function f() { n++; if (performance.now() - t0 < 2000) requestAnimationFrame(f); else r(n / 2); } requestAnimationFrame(f); })""")

async def main():
    async with async_playwright() as p:
        b = await p.chromium.launch(channel="chrome", headless=True, args=ARGS)
        kw = {} if PROBE else {"record_video_dir": OUT, "record_video_size": {"width": 1600, "height": 900}}
        ctx = await b.new_context(viewport={"width": 1600, "height": 900}, **kw)
        page = await ctx.new_page()
        await page.goto(URL)
        await page.wait_for_function("document.getElementById('clock').textContent.includes('/')", timeout=180000)
        await page.wait_for_timeout(2500)
        print("gpu:", await page.evaluate("""() => { const g = document.createElement('canvas').getContext('webgl2');
            const e = g.getExtension('WEBGL_debug_renderer_info'); return e ? g.getParameter(e.UNMASKED_RENDERER_WEBGL) : '?'; }"""))
        print("fps idle:", await fps(page))
        if PROBE:
            await b.close(); return
        view = page.locator("#view"); box = await view.bounding_box()
        cx, cy = box["x"] + box["width"] / 2, box["y"] + box["height"] / 2
        async def orbit(dx, secs, dy=0):
            await page.mouse.move(cx, cy); await page.mouse.down()
            n = int(secs * 30)
            for i in range(n):
                await page.mouse.move(cx + dx * (i + 1) / n, cy + dy * (i + 1) / n); await page.wait_for_timeout(33)
            await page.mouse.up()
        # 100x is not in the menu; add it for the recording only
        await page.evaluate("""() => { const s = document.getElementById('speed'); const o = new Option('100×', '100');
            s.add(o); s.value = '100'; }""")
        await orbit(-120, 2.5, -20)
        await page.click("#play")
        await page.wait_for_timeout(9000)
        await page.select_option("#follow", "spot1"); await page.wait_for_timeout(7000)
        await page.select_option("#follow", "crane"); await page.wait_for_timeout(5000)
        await page.select_option("#follow", "")
        await page.mouse.move(cx, cy)
        for _ in range(45):
            await page.mouse.wheel(0, 120); await page.wait_for_timeout(66)
        await page.wait_for_function("document.getElementById('play').textContent === '▶'", timeout=120000)
        await page.wait_for_timeout(1000)
        await orbit(260, 6)
        await page.wait_for_timeout(1500)
        await ctx.close(); await b.close()
        print("video:", glob.glob(os.path.join(OUT, "*.webm")))

asyncio.run(main())
