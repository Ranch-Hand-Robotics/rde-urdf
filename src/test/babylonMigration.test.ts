import * as assert from 'node:assert/strict';
import * as fs from 'node:fs';
import { createRequire } from 'node:module';
import { test } from 'node:test';
import { runInNewContext } from 'node:vm';
import * as ts from 'typescript';

const requirePackage = createRequire(import.meta.url);

function evaluateSource(name: string, context: Record<string, unknown>) {
    const source = fs.readFileSync(new URL(`../${name}.ts`, import.meta.url), 'utf8');
    const compiled = ts.transpileModule(source, {
        compilerOptions: { module: ts.ModuleKind.CommonJS, target: ts.ScriptTarget.ES2020 },
    }).outputText;
    return runInNewContext(compiled, context);
}

test('OpenSCAD adapter uses the current ROS customizer parser', () => {
    const exports: Record<string, Function> = {};
    evaluateSource('openscad', { exports, require: requirePackage });
    const result = exports.parseOpenSCADCustomizerVariables(
        '/* [Dimensions] */\nsize = 10; // [1:20]\ncube(size);'
    );
    assert.equal(result.variables[0].name, 'size');
    assert.equal(result.variables[0].tab, 'Dimensions');
    assert.equal(result.variables[0].defaultValue, 10);
    assert.deepEqual(Array.from(result.warnings), []);
});

test('file-based OpenSCAD conversion uses the Node worker, not the browser request API', async () => {
    const calls: unknown[][] = [];
    const trace = { appendLine: () => {} };
    const exports: Record<string, Function> = {};
    evaluateSource('openscad', {
        exports,
        require: (id: string) => id.endsWith('/openscad') ? {
            convertOpenSCAD: () => assert.fail('Browser conversion API must not receive a file path'),
            convertOpenSCADWithNodeWorker: async (...args: unknown[]) => {
                calls.push(args);
                return 'model.stl';
            },
        } : requirePackage(id),
    });
    assert.equal(await exports.convertOpenSCAD('model.scad', trace), 'model.stl');
    assert.deepEqual(calls, [['model.scad', trace]]);
});

test('preview applies initial camera defaults without resetting the camera on refresh', async () => {
    const handlers = new Map<string, Function>();
    const camera = { alpha: 0, beta: 0, radius: 1 };
    const scene = {
        getMeshByName: () => undefined,
        render: () => {},
        debugLayer: { hide: () => {} },
        createDefaultXRExperienceAsync: async () => assert.fail('WebXR must not start on non-HTTPS previews'),
    };
    class RobotScene {
        camera = camera;
        scene = scene;
        engine = { runRenderLoop: () => {}, resize: () => {} };
        ground = {};
        readyToRender = false;
        createScene() {}
        createUI() {}
        setDefaultCameraPosition() {}
        setCameraRadius(radius: number) { this.camera.radius = radius; }
        setBackgroundColor() {}
        setGridProperties() {}
        setMirrorProperties() {}
    }
    evaluateSource('webview/webview', {
        exports: {},
        require: (id: string) => {
            if (id === '@ranchhandrobotics/babylon_ros') {
                return { RobotScene };
            }
            assert.ok(['babylonjs', 'babylonjs-materials',
                '@ranchhandrobotics/babylon-collada-loader'].includes(id), `Unexpected import: ${id}`);
            return {};
        },
        window: {
            location: { protocol: 'http:' },
            addEventListener: (name: string, handler: Function) => handlers.set(name, handler),
        },
        document: { getElementById: () => null },
        acquireVsCodeApi: () => ({ postMessage: () => {} }),
    });
    await handlers.get('load')!();
    const colors = {
        command: 'colors',
        defaultCameraAlpha: 2,
        defaultCameraBeta: 1.5,
        defaultCameraRadius: 3,
        cameraRadius: 3,
        mirrorReflectivity: 0,
    };
    handlers.get('message')!({ data: colors });
    assert.deepEqual(camera, { alpha: 2, beta: 1.5, radius: 3 });
    Object.assign(camera, { alpha: 4, beta: 0.5, radius: 8 });
    handlers.get('message')!({ data: colors });
    assert.deepEqual(camera, { alpha: 4, beta: 0.5, radius: 8 });
});
