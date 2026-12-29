/* Run against a local Start-SaberArena.ps1 server with Playwright installed under build/arena. */
const {chromium} = require("../../build/arena/node_modules/playwright");
const assert = require("node:assert/strict");
const path = require("node:path");

// The styles of the plugin's own assist and the sliders.
async function variants(page, arena, errors) {
  page.on("console", msg => { if (msg.type() === "error") errors.push(msg.text()); });
  page.on("pageerror", error => errors.push(error.message));
  await page.goto(arena);
  await page.locator("#status").waitFor({state:"hidden",timeout:15000});
  const active = name => page.locator(".modes [aria-pressed=true]").getByText(name).waitFor({timeout:10000});
  await active("In game");
  const cut = async () => {
    await page.keyboard.press("t");
    await page.getByText("Ready",{exact:true}).waitFor({timeout:10000});
    await page.keyboard.press("j");
    await page.getByText("Light 1",{exact:true}).waitFor({timeout:10000});
  };
  for (const [key, name] of [["1","Off"],["3","Real steps"],["4","Light touch"],["5","Crosshair"],["2","In game"]]) {
    await page.keyboard.press(key);
    await active(name);
    await cut();
  }
  // A change waits for the next swing.
  await page.keyboard.press("3");
  assert.match(await page.locator("#description").innerText(), /Next swing/);
  await active("Real steps");
  await page.keyboard.press("g");
  const pull = page.locator("#sliders input").first();
  await pull.fill("0.8");
  await active("Yours");
  assert.match(await page.locator("#sliders output").first().innerText(), /^0.8 m$/);
  assert.equal(await page.locator("#sliders input").last().isChecked(), true);
  await cut();
  await page.screenshot({path:path.resolve(__dirname,"../../build/arena/yours.png")});
  await page.reload();
  await page.locator("#status").waitFor({state:"hidden",timeout:15000});
  await page.keyboard.press("6");
  await active("Yours");
  assert.match(await page.locator("#sliders output").first().textContent(), /^0.8 m$/);
}

async function run() {
  const browser = await chromium.launch({channel:"msedge", headless:true,
    args:["--enable-unsafe-swiftshader","--ignore-gpu-blocklist"]});
  try {
    const page = await browser.newPage({viewport:{width:1366,height:768}});
    const errors = [];
    page.on("console", msg => {
      if (msg.type() === "error") errors.push(msg.text());
      if (msg.type() === "warning") console.warn(msg.text().slice(0,150));
    });
    page.on("pageerror", error => { errors.push(error.message); console.error(error); });
    const arena = "http://127.0.0.1:" + (process.argv[2] || "18761");
    await page.goto(arena + "/?prototypes");
    const shot = name => page.screenshot({path:path.resolve(__dirname,"../../build/arena/"+name+".png")});
    await page.locator("#status").waitFor({state:"hidden",timeout:15000});
    const active = index => page.locator('[data-mode="'+index+'"][aria-pressed=true]').waitFor({timeout:10000});
    await page.keyboard.press("2");
    await active(1);
    await shot("adaptive");
    await page.keyboard.down("w");
    await page.waitForFunction(()=>parseFloat(document.querySelector("#speed").textContent)>1);
    await page.keyboard.press("j");
    await page.getByText("Light 1",{exact:true}).waitFor({timeout:10000});
    await page.keyboard.up("w");
    await page.keyboard.press("3");
    await active(2);
    await page.keyboard.press("t");
    await page.keyboard.press("j");
    await page.locator("#hits").getByText("1",{exact:true}).waitFor({timeout:10000});
    await shot("contact");
    await page.keyboard.press("4");
    await active(3);
    assert.match(await page.locator("#description").innerText(), /Turn into the cut/);
    await page.keyboard.press("t");
    await page.getByText("Ready",{exact:true}).waitFor();
    await page.locator("#hits").getByText("0",{exact:true}).waitFor();
    await page.keyboard.press("j");
    await page.getByText("Light 1",{exact:true}).waitFor();
    if ((await page.locator("#source").innerText()).startsWith("Genesis")) {
      await page.locator("#hits").getByText("1",{exact:true}).waitFor({timeout:10000});
    }
    await shot("dynamic");
    await page.keyboard.press("5");
    await active(4);
    assert.match(await page.locator("#description").innerText(), /face the camera/);
    await page.keyboard.press("t");
    await page.getByText("Ready",{exact:true}).waitFor();
    await page.locator("#hits").getByText("0",{exact:true}).waitFor();
    await page.keyboard.press("j");
    await page.getByText(/^Light \d$/).waitFor();
    if ((await page.locator("#source").innerText()).startsWith("Genesis")) {
      await page.locator("#hits").getByText("1",{exact:true}).waitFor({timeout:10000});
    }
    await shot("duelist");
    await page.keyboard.press("r");
    await page.getByText("Ready",{exact:true}).waitFor();
    await page.keyboard.press("l");
    await page.getByText("Heavy",{exact:true}).waitFor({timeout:10000});
    await page.keyboard.press("p");
    assert.match(await page.locator("#status").innerText(), /Paused/);
    await page.keyboard.press("p");
    await page.locator("[data-mode='0']").click();
    await active(0);
    await page.keyboard.press("m");
    assert.equal(await page.locator("#motion").getAttribute("aria-pressed"),"true");
    await page.keyboard.press("r");
    await page.getByText("Ready",{exact:true}).waitFor({timeout:10000});
    await shot("freeform");
    await page.locator("canvas").click();
    await page.locator("#lock").getByText("Esc",{exact:true}).waitFor({timeout:5000});
    await page.mouse.click(630,360);
    await page.getByText("Light 1",{exact:true}).waitFor({timeout:5000});
    await page.evaluate(() => {
      const pad = {mapping:"standard", axes:[.8,0,0,0], buttons:Array.from({length:17},(_,i)=>({pressed:i===4}))};
      Object.defineProperty(navigator,"getGamepads",{value:()=>[pad]});
    });
    await page.locator("#pad").waitFor({state:"visible"});
    await active(4);
    await page.waitForFunction(()=>parseFloat(document.querySelector("#speed").textContent)>1);
    // Keep LB held while handing mouse control back to the browser.
    await page.evaluate(() => document.exitPointerLock());
    await page.waitForFunction(()=>document.querySelector("#lock").textContent === "Click arena");
    await page.evaluate(() => new Promise(resolve => requestAnimationFrame(() => requestAnimationFrame(() => resolve()))));
    assert.match(await page.locator("#description").innerText(), /face the camera/);
    await page.evaluate(() => {
      const buttons = navigator.getGamepads()[0].buttons;
      buttons[4].pressed = false;
      buttons[5].pressed = true;
    });
    await active(0);
    await variants(await browser.newPage({viewport:{width:1366,height:768}}), arena, errors);
    assert.deepEqual(errors,[]);
    console.log("Arena browser checks passed");
  } finally {
    await browser.close();
  }
}
run().catch(error=>{console.error(error);process.exitCode=1;});
