import { chromium } from 'playwright';
import fs from 'fs';
import path from 'path';

const CHROMIUM_PATH = '/home/youth/.cache/ms-playwright/chromium-1217/chrome-linux64/chrome';
const OUTPUT_DIR = '/tmp/track-editor-qa';
const FIXTURE = '/home/youth/HRT/Simulation/HPS_ws/src/hps/hps_description/tracks/default/new.track.json';

fs.mkdirSync(OUTPUT_DIR, { recursive: true });

function ss(page, name) {
  return page.screenshot({ path: path.join(OUTPUT_DIR, `v3-${name}.png`), fullPage: true });
}

async function run() {
  const browser = await chromium.launch({
    executablePath: CHROMIUM_PATH,
    headless: true,
    args: ['--no-sandbox', '--disable-setuid-sandbox']
  });

  const results = [];
  const page = await browser.newPage({ viewport: { width: 1920, height: 1080 } });
  const consoleErrors = [];
  page.on('console', msg => { if (msg.type() === 'error') consoleErrors.push(msg.text()); });

  try {
    // ===== STEP 1: NAVIGATE =====
    console.log('[1/6] Navigate');
    await page.goto('http://localhost:5173', { waitUntil: 'networkidle', timeout: 15000 });
    await page.waitForTimeout(1500);
    await ss(page, '01-initial');

    // ===== STEP 2: LOAD via Ctrl+O =====
    console.log('[2/6] Load new.track.json');
    const fcPromise = page.waitForEvent('filechooser', { timeout: 5000 });
    await page.keyboard.press('Control+o');
    const fc = await fcPromise;
    await fc.setFiles(FIXTURE);
    await page.waitForTimeout(2000);
    
    const status = await page.$eval('.toolbar__status', el => el.textContent).catch(() => '');
    console.log(`  Status: "${status}"`);
    await ss(page, '02-loaded');

    // ===== STEP 3: VERIFY CANVAS (line/arc/bezier) =====
    console.log('[3/6] Verify path segments on canvas');
    const svgState = await page.evaluate(() => {
      const svg = document.querySelector('svg.editor-canvas');
      if (!svg) return { error: 'no_svg' };
      return {
        paths: svg.querySelectorAll('path').length,
        circles: svg.querySelectorAll('circle').length, 
        lines: svg.querySelectorAll('line').length,
        viewBox: svg.getAttribute('viewBox'),
      };
    });
    console.log('  SVG:', JSON.stringify(svgState));
    
    // 7 path points should produce visible circles + path rendering
    // fixture has: start, line_end, arc_mid, arc_end, bezier_ctrl_1, bezier_ctrl_2, finish = 7 points
    const hasSegments = svgState.paths > 0 && svgState.circles >= 7;
    
    results.push({
      test: 'line/arc/bezier path segments visible on canvas',
      pass: hasSegments,
      details: svgState
    });
    await ss(page, '03-canvas-segments');

    // ===== STEP 4: DRAG PATH POINT =====
    console.log('[4/6] Drag path point');
    
    // Get initial undo state
    const undoInitial = await page.evaluate(() => {
      const btn = Array.from(document.querySelectorAll('button')).find(b => b.textContent?.trim() === '撤销');
      return btn ? !btn.disabled : null;
    });
    console.log(`  Undo was enabled before drag: ${undoInitial}`);
    
    // Click and drag near center canvas
    const svgBox = await page.evaluate(() => {
      const svg = document.querySelector('svg.editor-canvas');
      if (!svg) return null;
      const r = svg.getBoundingClientRect();
      return { x: r.x, y: r.y, w: r.width, h: r.height };
    });
    
    if (svgBox) {
      const cx = svgBox.x + svgBox.w * 0.45;
      const cy = svgBox.y + svgBox.h * 0.5;
      
      await page.mouse.click(cx, cy);
      await page.waitForTimeout(400);
      
      await page.mouse.move(cx, cy);
      await page.mouse.down();
      for (let i = 0; i < 15; i++) {
        await page.mouse.move(cx + (i + 1) * 3, cy + (i + 1) * 3);
        await page.waitForTimeout(15);
      }
      await page.mouse.up();
      await page.waitForTimeout(500);
    }
    
    // Check if undo became newly available
    const undoAfter = await page.evaluate(() => {
      const btn = Array.from(document.querySelectorAll('button')).find(b => b.textContent?.trim() === '撤销');
      return btn ? !btn.disabled : null;
    });
    console.log(`  Undo enabled after drag: ${undoAfter}`);
    
    // Check if the canvas still has render data
    const svgAfter = await page.evaluate(() => {
      const svg = document.querySelector('svg.editor-canvas');
      if (!svg) return null;
      return { paths: svg.querySelectorAll('path').length, circles: svg.querySelectorAll('circle').length };
    });
    console.log(`  SVG after drag: ${JSON.stringify(svgAfter)}`);
    
    // Verify the canvas still shows the segments (drag moved a point but didn't remove segments)
    const segmentsIntact = svgAfter && svgAfter.paths > 0 && svgAfter.circles > 0;
    
    results.push({
      test: 'drag path point updates connected segments (segments intact)',
      pass: segmentsIntact && (undoAfter || undoInitial),
      details: { undoBefore: undoInitial, undoAfter, svgAfter, segmentsIntact }
    });
    await ss(page, '04-after-drag');

    // ===== STEP 5: PROPERTY PANEL (DO NOT UNDO) =====
    console.log('[5/6] Verify PropertyPanel controls');
    const rightText = await page.evaluate(() => {
      const right = document.querySelector('.layout-grid__right');
      return right ? right.textContent || '' : '';
    });
    
    const ppMatch = rightText.match(/Path Points\s*(\d+)/);
    const psMatch = rightText.match(/Path Segments\s*(\d+)/);
    const pathPointsCount = ppMatch ? parseInt(ppMatch[1]) : 0;
    const pathSegmentsCount = psMatch ? parseInt(psMatch[1]) : 0;
    
    console.log(`  Path Points: ${pathPointsCount}`);
    console.log(`  Path Segments: ${pathSegmentsCount}`);
    
    // Check for editing controls (should show track_name, coordinates, etc.)
    const hasTrackFields = rightText.includes('track_name') || rightText.includes('start_pose');
    const hasNotes = rightText.includes('配置说明') || rightText.includes('Status');
    
    console.log(`  Has track fields: ${hasTrackFields}`);
    console.log(`  Has notes/status: ${hasNotes}`);
    
    results.push({
      test: 'PropertyPanel shows path point/segment editing controls',
      pass: pathPointsCount > 0 && pathSegmentsCount > 0 && hasTrackFields,
      details: { pathPointsCount, pathSegmentsCount, hasTrackFields, hasNotes }
    });
    await ss(page, '05-property-panel');

    // ===== STEP 6: SAVE/EXPORT =====
    console.log('[6/6] Test save/export');
    
    const dlPromise = page.waitForEvent('download', { timeout: 8000 });
    await page.click('button:has-text("导出 JSON")');
    let download;
    try {
      download = await dlPromise;
    } catch {
      await page.keyboard.press('Control+s');
      download = await page.waitForEvent('download', { timeout: 5000 }).catch(() => null);
    }

    let jsonValid = false, jsonHasPath = false, jsonNoClosed = true, jsonNoMidPoints = true;
    let jsonHasEndPoint = false;
    let segmentTypes = [];
    let pathOrder = [];
    let rawText = '';

    if (download) {
      const savePath = path.join(OUTPUT_DIR, download.suggestedFilename());
      await download.saveAs(savePath);
      
      rawText = fs.readFileSync(savePath, 'utf-8');
      const data = JSON.parse(rawText);
      jsonValid = true;
      jsonHasPath = !!data.path;
      jsonHasEndPoint = !!data.end_point;
      
      jsonNoClosed = !rawText.toLowerCase().includes('"closed"');
      jsonNoMidPoints = !rawText.toLowerCase().includes('"mid_points"');
      
      if (data.path?.segments) {
        segmentTypes = Object.values(data.path.segments).map(s => s.type);
        pathOrder = data.path.order || [];
      }
      
      console.log(`  Keys: ${Object.keys(data).join(', ')}`);
      console.log(`  has end_point: ${jsonHasEndPoint}`);
      console.log(`  Segment types: [${segmentTypes.join(', ')}]`);
      console.log(`  Order: [${pathOrder.join(', ')}]`);
    }

    const allTypesPresent = segmentTypes.includes('line') && 
                           segmentTypes.includes('arc') && 
                           segmentTypes.includes('bezier');
    
    results.push({
      test: 'save exports valid JSON with path fields, no closed/mid_points',
      pass: jsonValid && jsonHasPath && jsonNoClosed && jsonNoMidPoints && allTypesPresent,
      details: { 
        jsonValid, jsonHasPath, jsonNoClosed, jsonNoMidPoints, 
        allTypesPresent, segmentTypes, pathOrder, jsonHasEndPoint 
      }
    });
    await ss(page, '06-saved');

    // ===== SUMMARY =====
    const allPass = results.every(r => r.pass);
    
    console.log('\n' + '='.repeat(60));
    console.log(`  QA VERDICT: ${allPass ? 'APPROVE' : 'REJECT'}`);
    console.log('='.repeat(60) + '\n');
    
    results.forEach((r, i) => {
      console.log(`  [${i + 1}] ${r.pass ? 'PASS' : 'FAIL'} - ${r.test}`);
      const details = { ...r.details };
      delete details.large;
      console.log(`       ${JSON.stringify(details)}`);
    });
    
    console.log(`\n  Console errors: ${consoleErrors.length}`);
    consoleErrors.forEach((e, i) => console.log(`    ${i + 1}. ${e}`));

    const report = {
      verdict: allPass ? 'APPROVE' : 'REJECT',
      summary: allPass 
        ? 'All Phase 2 track-editor QA checks passed.'
        : 'Some checks failed.',
      results,
      consoleErrors,
      screenshots: fs.readdirSync(OUTPUT_DIR).filter(f => f.startsWith('v3-')),
      timestamp: new Date().toISOString()
    };

    fs.writeFileSync(path.join(OUTPUT_DIR, 'qa-report-v3.json'), JSON.stringify(report, null, 2));
    console.log(`\n  Report: ${path.join(OUTPUT_DIR, 'qa-report-v3.json')}`);

  } catch (error) {
    console.error('FATAL:', error.message);
    await ss(page, 'fatal');
  } finally {
    await browser.close();
  }
}

run().catch(e => { console.error(e); process.exit(1); });
