import * as assert from 'node:assert/strict';
import * as fs from 'node:fs';
import { test } from 'node:test';
import { runInNewContext } from 'node:vm';
import { JSDOM } from 'jsdom';
import * as ts from 'typescript';

async function loadWebview() {
    const dom = new JSDOM(`
        <div id="renderContainer"><canvas id="renderCanvas"></canvas></div>
        <aside id="customizerPane">
            <input id="customizerAutoPreview" type="checkbox">
            <button id="customizerApply"></button>
            <div id="customizerVariables"></div>
        </aside>`);
    const listeners = new Map<string, Function>();
    const frames: FrameRequestCallback[] = [];
    const messages: Array<{ command: string; values?: Record<string, unknown> }> = [];
    let uiCreations = 0;
    let sceneCreations = 0;
    let resizes = 0;
    const camera = { alpha: 0.7, beta: 1.2, radius: 5 };
    class RobotScene {
        camera = camera;
        scene = {
            getMeshByName: () => null,
            createDefaultXRExperienceAsync: async () => ({}),
        };
        engine = {
            runRenderLoop() {},
            resize() { resizes++; },
        };
        createScene(canvas: HTMLCanvasElement) {
            assert.equal(canvas, dom.window.document.getElementById('renderCanvas'));
            sceneCreations++;
        }
        createUI() { uiCreations++; }
    }
    const mocks: Record<string, unknown> = {
        babylonjs: {},
        'babylonjs-materials': {},
        '@ranchhandrobotics/babylon_ros': { RobotScene },
        '@polyhobbyist/babylon-collada-loader': {},
        'babylonjs-gui': {},
    };
    const source = fs.readFileSync(new URL('../webview/webview.ts', import.meta.url), 'utf8');
    const { outputText } = ts.transpileModule(source, {
        compilerOptions: { module: ts.ModuleKind.CommonJS, target: ts.ScriptTarget.ES2020 },
    });
    runInNewContext(outputText, {
        exports: {},
        require: (id: string) => {
            assert.ok(id in mocks, `Unexpected import: ${id}`);
            return mocks[id];
        },
        acquireVsCodeApi: () => ({ postMessage: (message: typeof messages[number]) => messages.push(message) }),
        document: dom.window.document,
        window: { addEventListener: (name: string, callback: Function) => listeners.set(name, callback) },
        requestAnimationFrame: (callback: FrameRequestCallback) => frames.push(callback),
    });
    await listeners.get('load')!();
    return {
        dom,
        camera,
        messages,
        counts: () => ({ uiCreations, sceneCreations, resizes }),
        send: (data: object) => listeners.get('message')!({ data }),
        flushLayout: () => {
            while (frames.length) {
                frames.shift()!(0);
            }
        },
    };
}

const customizerModel = {
    variables: [{
        name: 'size', valueType: 'number', defaultValue: 10, tab: 'Dimensions', widget: 'spinbox',
    }],
    warnings: [],
};

test('webview delegates navigation UI to RobotScene without an overlay canvas', async t => {
    const webview = await loadWebview();
    t.after(() => webview.dom.window.close());
    assert.equal(webview.counts().uiCreations, 1);
    assert.equal(webview.counts().sceneCreations, 1);
    assert.equal(webview.dom.window.document.querySelectorAll('canvas').length, 1);
    assert.equal(webview.dom.window.document.getElementById('gizmoContainer'), null);
});

test('customizer visibility and parameter updates reuse and resize the navigation scene', async t => {
    const webview = await loadWebview();
    t.after(() => webview.dom.window.close());
    const { document, Event } = webview.dom.window;
    const initialResizes = webview.counts().resizes;
    const pose = { ...webview.camera };
    const show = (size: number) => webview.send({
        command: 'openscadCustomizerModel', model: customizerModel,
        enabled: true, overrides: { size }, autoPreview: false,
    });

    show(12);
    webview.flushLayout();
    assert.ok(document.getElementById('customizerPane')!.classList.contains('visible'));
    assert.ok(webview.counts().resizes > initialResizes);

    const size = document.querySelector<HTMLInputElement>('[data-customizer-name="size"]')!;
    size.value = '15';
    size.dispatchEvent(new Event('change'));
    document.getElementById('customizerApply')!.click();
    const apply = webview.messages.find(message => message.command === 'openscadCustomizerSetValues');
    assert.equal(apply?.values?.size, 15);
    show(15);
    assert.equal(document.querySelector<HTMLInputElement>('[data-customizer-name="size"]')!.value, '15');

    const visibleResizes = webview.counts().resizes;
    webview.send({ command: 'openscadCustomizerModel', model: customizerModel, enabled: false });
    webview.flushLayout();
    assert.ok(!document.getElementById('customizerPane')!.classList.contains('visible'));
    assert.ok(webview.counts().resizes > visibleResizes);
    assert.deepEqual(webview.camera, pose);
    assert.equal(webview.counts().uiCreations, 1);
    assert.equal(webview.counts().sceneCreations, 1);
    assert.equal(document.querySelectorAll('canvas').length, 1);
});
