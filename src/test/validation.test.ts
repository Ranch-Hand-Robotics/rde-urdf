import * as assert from 'node:assert/strict';
import * as fs from 'node:fs';
import { createRequire } from 'node:module';
import * as os from 'node:os';
import * as path from 'node:path';
import { test } from 'node:test';
import { runInNewContext } from 'node:vm';
import * as ts from 'typescript';
import { DOMParser } from '@xmldom/xmldom';

const require = createRequire(import.meta.url);

function loadModule<T>(name: string, mocks: Record<string, unknown>): T {
    const source = fs.readFileSync(new URL(`../${name}.ts`, import.meta.url), 'utf8');
    const compiled = ts.transpileModule(source, {
        compilerOptions: { module: ts.ModuleKind.CommonJS, target: ts.ScriptTarget.ES2020 },
    }).outputText;
    const exports = {};
    runInNewContext(compiled, {
        exports,
        __dirname: path.dirname(require.resolve('@ranchhandrobotics/babylon_ros/openscad')),
        require: (id: string) => {
            assert.ok(id in mocks, `Unexpected import: ${id}`);
            return mocks[id];
        },
        setTimeout: (callback: () => Promise<void>) => {
            validationTimers.push(callback);
            return 1;
        },
        clearTimeout: () => {},
    });
    return exports as T;
}

const customizerApi = require('@ranchhandrobotics/babylon_ros');

const validationTimers: Array<() => Promise<void>> = [];

class Position {
    line: number;
    character: number;

    constructor(line: number, character: number) {
        this.line = line;
        this.character = character;
    }
}

class Range {
    start: Position;
    end: Position;

    constructor(start: Position | number, end: Position | number, endLine?: number, endCharacter?: number) {
        this.start = typeof start === 'number' ? new Position(start, end as number) : start;
        this.end = typeof end === 'number' ? new Position(endLine!, endCharacter!) : end;
    }
}

class Diagnostic {
    source?: string;
    range: Range;
    message: string;
    severity: number;

    constructor(range: Range, message: string, severity: number) {
        this.range = range;
        this.message = message;
        this.severity = severity;
    }
}

function createHarness(filename: string, text: string) {
    let diagnostics: Diagnostic[] = [];
    const lines = text.split('\n');
    const document = {
        fileName: filename,
        uri: { fsPath: filename },
        getText: () => text,
        lineCount: lines.length,
        lineAt: (line: number) => ({ text: lines[line] }),
    };
    const vscode = {
        Position,
        Range,
        Diagnostic,
        DiagnosticSeverity: { Error: 0, Warning: 1 },
        languages: {
            createDiagnosticCollection: () => ({
                set: (_uri: unknown, values: Diagnostic[]) => { diagnostics = values; },
                dispose() {},
            }),
        },
        workspace: { workspaceFolders: [{ uri: { fsPath: 'workspace' } }] },
    };
    return { document, vscode, diagnostics: () => diagnostics };
}

interface Provider {
    validateDocument(document: ReturnType<typeof createHarness>['document']): Promise<void>;
    dispose(): void;
}

test('OpenSCAD locates real compiler errors and warnings in unsaved content', async () => {
    const { compileOpenSCAD }: typeof import('../openscadCompiler') =
        await import(new URL('../openscadCompiler.ts', import.meta.url).href);
    const dependency = require.resolve('@ranchhandrobotics/babylon_ros/openscad');
    const wasmDirectory = path.join(path.dirname(dependency), 'openscad-wasm-build', 'dist');
    const openscad = {
        validateOpenSCAD: (filename: string, content: string) => compileOpenSCAD(wasmDirectory, content, filename),
    };
    for (const [content, expected] of [
        ['echo("ERROR: not a compiler error");\ncube(1);', undefined],
        ['// Header\r\n\r\n  cube(1 @ 2);', { message: /Parser error: syntax error/, severity: 0, line: 2, start: 2, end: 14 }],
        ['// ignored }\r\n/* ignored ) */\r\necho("escaped \\" ]");\r\ncube(1); ]', { message: /Unexpected "\]".*no matching "\["/, severity: 0, line: 3, start: 9, end: 10 }],
        ['cube(1));', { message: /Unexpected "\)".*no matching "\("/, severity: 0, line: 0, start: 7, end: 8 }],
        ['if (true) {\n  cube(1);\n}}\n', { message: /Unexpected "}".*no matching "{"/, severity: 0, line: 2, start: 1, end: 2 }],
        ['cube([1, 2, 3));', { message: /Unexpected "\)"; expected "\]" to close "\["/, severity: 0, line: 0, start: 13, end: 14 }],
        ['cube(1 @ 2);\n]', { message: /Parser error: syntax error/, severity: 0, line: 0, start: 0, end: 12 }],
        ['// Header\n\nmodule m() {\n cube(1);\n', { message: /Parser error: syntax error/, severity: 0, line: 3, start: 8, end: 9 }],
        ['// Header\n\nmissing();', { message: /Ignoring unknown module 'missing'/, severity: 1, line: 2, start: 0, end: 10 }],
    ] as const) {
        const harness = createHarness('unsaved.scad', content);
        const { OpenSCADValidationProvider } = loadModule<{ OpenSCADValidationProvider: new () => Provider }>(
            'openscadValidation', { vscode: harness.vscode, './openscad': openscad }
        );
        const provider = new OpenSCADValidationProvider();
        try {
            await provider.validateDocument(harness.document);
            const pendingValidation = validationTimers.pop();
            assert.ok(pendingValidation, 'OpenSCAD validation should be scheduled');
            await pendingValidation();
            const diagnostics = harness.diagnostics();
            assert.equal(diagnostics.length, expected ? 1 : 0, JSON.stringify(diagnostics));
            if (expected) {
                const [diagnostic] = diagnostics;
                assert.match(diagnostic.message, expected.message);
                assert.equal(diagnostic.severity, expected.severity);
                assert.deepEqual(diagnostic.range.start, new Position(expected.line, expected.start));
                assert.deepEqual(diagnostic.range.end, new Position(expected.line, expected.end));
            }
        } finally {
            provider.dispose();
        }
    }
});

test('OpenSCAD resolves relative use and nested includes from the source directories', async () => {
    const { compileOpenSCAD }: typeof import('../openscadCompiler') =
        await import(new URL('../openscadCompiler.ts', import.meta.url).href);
    const dependency = require.resolve('@ranchhandrobotics/babylon_ros/openscad');
    const wasmDirectory = path.join(path.dirname(dependency), 'openscad-wasm-build', 'dist');
    const directory = await fs.promises.mkdtemp(path.join(os.tmpdir(), 'openscad-validation-'));
    const nested = path.join(directory, 'nested');
    const moduleFile = path.join(nested, 'power_injector.scad');
    const dimensions = path.join(directory, 'dimensions.scad');
    const input = path.join(directory, 'forearm.scad');
    try {
        await fs.promises.mkdir(nested);
        await fs.promises.writeFile(moduleFile, 'include <../dimensions.scad>\nmodule housing() { dimensions(); }');
        await fs.promises.writeFile(dimensions, 'module dimensions() { cube(1); }');
        const source = 'use <./nested/power_injector.scad>\nhousing();';
        const valid = await compileOpenSCAD(wasmDirectory, source, input);
        assert.equal(valid.valid, true);
        assert.deepEqual(valid.warnings, []);

        const openscad = loadModule<typeof import('../openscad')>('openscad', {
            '@ranchhandrobotics/babylon_ros': customizerApi,
            '@ranchhandrobotics/babylon_ros/openscad': require('@ranchhandrobotics/babylon_ros/openscad'),
            fs,
            path,
            vscode: {
                Uri: { file: (fsPath: string) => ({ fsPath }) },
                workspace: {
                    getWorkspaceFolder: () => ({ uri: { fsPath: directory } }),
                    getConfiguration: (section: string, uri: { fsPath: string }) => {
                        assert.equal(section, 'urdf-editor');
                        assert.equal(uri.fsPath, input);
                        return { get: (key: string) => key === 'OpenSCADLibraryPaths' ? ['${workspaceFolder}/nested'] : [] };
                    },
                },
            },
            './openscadCompiler': {
                compileOpenSCAD: (_runtime: string, text: string, file: string, paths: string[]) =>
                    compileOpenSCAD(wasmDirectory, text, file, paths),
            },
        });
        const library = await openscad.validateOpenSCAD(input, 'use <power_injector.scad>\nhousing();');
        assert.deepEqual(library.errors, []);
        assert.deepEqual(library.warnings, []);

        const missing = await compileOpenSCAD(wasmDirectory, 'include <./missing.scad>\ncube(1);', input);
        assert.ok(missing.warnings.some(warning => /missing\.scad.*in file \/input\.scad, line 1/.test(warning)));
    } finally {
        await fs.promises.unlink(moduleFile).catch(error => { if (error.code !== 'ENOENT') { throw error; } });
        await fs.promises.unlink(dimensions).catch(error => { if (error.code !== 'ENOENT') { throw error; } });
        await fs.promises.rmdir(nested);
        await fs.promises.rmdir(directory);
    }
});

test('OpenSCAD preview can parse visible customizer variables', () => {
    const openscad = loadModule<typeof import('../openscad')>('openscad', {
        vscode: {},
        '@ranchhandrobotics/babylon_ros': customizerApi,
        '@ranchhandrobotics/babylon_ros/openscad': require('@ranchhandrobotics/babylon_ros/openscad'),
        fs,
        path,
        './openscadCompiler': {},
    });
    const result = openscad.parseOpenSCADCustomizerVariables('size = 5;\n/* [Hidden] */\ninternal = 3;');
    assert.deepEqual(result.variables.map(({ name, defaultValue }) => [name, defaultValue]), [['size', 5]]);
    assert.equal(result.warnings.length, 0);
});

for (const extension of ['urdf', 'xacro']) {
    test(`Valid ${extension} has no XML configuration errors`, async () => {
        const harness = createHarness(`robot.${extension}`,
            '<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="test"><link name="base"/></robot>');
        const { URDFXacroValidationProvider } = loadModule<{ URDFXacroValidationProvider: new () => Provider }>(
            'urdfXacroValidation', { vscode: harness.vscode, '@xmldom/xmldom': { DOMParser } }
        );
        const provider = new URDFXacroValidationProvider();
        try {
            await provider.validateDocument(harness.document);
            assert.equal(harness.diagnostics().length, 0);
        } finally {
            provider.dispose();
        }
    });
}

test('URDF syntax errors retain parser locations without duplicate errors', async () => {
    const harness = createHarness('robot.urdf', '<robot name="test">\n<link>\n</robot>');
    const { URDFXacroValidationProvider } = loadModule<{ URDFXacroValidationProvider: new () => Provider }>(
        'urdfXacroValidation', { vscode: harness.vscode, '@xmldom/xmldom': { DOMParser } }
    );
    const provider = new URDFXacroValidationProvider();
    try {
        await provider.validateDocument(harness.document);
        const diagnostics = harness.diagnostics();
        assert.equal(diagnostics.length, 1);
        assert.match(diagnostics[0].message, /tag mismatch/);
        assert.equal(diagnostics[0].range.start.line, 1);
        assert.equal(diagnostics[0].range.start.character, 6);
    } finally {
        provider.dispose();
    }
});

test('URDF structure validation still reports missing robot names', async () => {
    const harness = createHarness('robot.urdf', '<robot><link name="base"/></robot>');
    const { URDFXacroValidationProvider } = loadModule<{ URDFXacroValidationProvider: new () => Provider }>(
        'urdfXacroValidation', { vscode: harness.vscode, '@xmldom/xmldom': { DOMParser } }
    );
    const provider = new URDFXacroValidationProvider();
    try {
        await provider.validateDocument(harness.document);
        assert.ok(harness.diagnostics().some(d => d.message === 'Robot element must have a "name" attribute'));
    } finally {
        provider.dispose();
    }
});
