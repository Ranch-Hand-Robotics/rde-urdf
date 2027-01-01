import * as assert from 'node:assert/strict';
import * as fs from 'node:fs';
import * as path from 'node:path';
import { test } from 'node:test';
import { runInNewContext } from 'node:vm';
import * as ts from 'typescript';

function loadModule(name: string, mocks: Record<string, unknown>): Record<string, Function> {
    const source = fs.readFileSync(new URL(`../${name}.ts`, import.meta.url), 'utf8');
    const compiled = ts.transpileModule(source, {
        compilerOptions: { module: ts.ModuleKind.CommonJS, target: ts.ScriptTarget.ES2020 },
    }).outputText;
    const exports: Record<string, Function> = {};
    runInNewContext(compiled, {
        exports,
        require: (id: string) => {
            assert.ok(id in mocks, `Unexpected import: ${id}`);
            return mocks[id];
        },
    });
    return exports;
}

async function exportParts(options: {
    profiles?: Record<string, object>;
    json?: string;
    selection?: number | 'cancel';
    withProfile?: boolean;
    parameterConfiguration?: { jsonContent: string; parameterSetName: string } | Array<{ fsPath: string }>;
    cancelFileDialog?: boolean;
    runs?: number;
    cancelAfter?: number;
    sourceText?: string;
    outputDirectory?: string;
    crossDevice?: boolean;
    fail?: (profile: string | undefined, part: string, format: string) => boolean;
} = {}) {
    const workspaceRoot = path.resolve('workspace');
    const sourcePath = path.join(workspaceRoot, 'models', 'robot.scad');
    const profilePath = path.join(workspaceRoot, 'configs', 'profiles.json');
    const files = new Map<string, string>([
        [sourcePath, options.sourceText ?? 'part = "assembly"; // [assembly, front_panel_2d]'],
    ]);
    if (options.profiles || options.json !== undefined) {
        files.set(profilePath,
            options.json ?? JSON.stringify({ parameterSets: options.profiles, fileFormatVersion: '1' }));
    }

    const commands = new Map<string, (uri: { fsPath: string }, configuration?: object) => Promise<void>>();
    const errors: string[] = [];
    const messages: string[] = [];
    const logs: string[] = [];
    const calls: Array<{ profile?: string; part: string; format: string; parameters: Record<string, unknown> }> = [];
    const pickerLabels: string[][] = [];
    const progress: Array<{ message: string }> = [];
    const progressTitles: string[] = [];
    const directories: string[] = [];
    let fileDialogs = 0;
    const token = { isCancellationRequested: false };
    let run = 0;
    const convert = async (format: string, exportOptions: {
        parameterOverrides?: { part: string };
        parameterConfiguration?: { parameterSetName: string; jsonContent: string };
    }) => {
        const profile = exportOptions.parameterConfiguration?.parameterSetName;
        const parameters = exportOptions.parameterConfiguration
            ? JSON.parse(exportOptions.parameterConfiguration.jsonContent).parameterSets[profile!]
            : exportOptions.parameterOverrides;
        const part = parameters.part;
        assert.equal(typeof part, 'string');
        calls.push({ profile, part, format, parameters });
        if (calls.length === options.cancelAfter) {
            token.isCancellationRequested = true;
        }
        if (options.fail?.(profile, part, format)) {
            return null;
        }
        const outputPath = sourcePath.replace(/\.scad$/, `.${format}`);
        files.set(outputPath, JSON.stringify({ profile, part, format, run }));
        return outputPath;
    };
    const vscode = {
        Uri: { file: (fsPath: string) => ({ fsPath }) },
        commands: {
            registerCommand: (id: string, callback: (uri: { fsPath: string }) => Promise<void>) => {
                commands.set(id, callback);
                return { dispose() {} };
            },
        },
        workspace: {
            getWorkspaceFolder: () => ({ uri: { fsPath: workspaceRoot } }),
            getConfiguration: () => ({
                get: (key: string, fallback: unknown) =>
                    key === 'OpenSCADPartsOutputDirectory' ? options.outputDirectory ?? '' : fallback,
            }),
        },
        ProgressLocation: { Notification: 1 },
        window: {
            showOpenDialog: async () => {
                fileDialogs++;
                return options.cancelFileDialog ? undefined : [{ fsPath: profilePath }];
            },
            showQuickPick: async (items: Array<{ label: string }>) => {
                pickerLabels.push(Array.from(items, item => item.label));
                return options.selection === 'cancel' ? undefined : items[options.selection ?? 0];
            },
            showErrorMessage: (message: string) => errors.push(message),
            showInformationMessage: (message: string) => messages.push(message),
            withProgress: async (options: { title: string }, task: Function) => {
                progressTitles.push(options.title);
                return task({ report: (update: { message: string }) => progress.push(update) }, token);
            },
        },
    };
    const mocks = {
        vscode,
        path,
        fs: {
            promises: {
                readFile: async (filename: string) => {
                    if (!files.has(filename)) {
                        throw Object.assign(new Error('File not found'), { code: 'ENOENT' });
                    }
                    return files.get(filename);
                },
                rm: async (filename: string) => { files.delete(filename); },
                mkdir: async (directory: string) => { directories.push(directory); },
                copyFile: async (from: string, to: string) => {
                    assert.ok(files.has(from));
                    files.set(to, files.get(from)!);
                },
                rename: async (from: string, to: string) => {
                    assert.ok(files.has(from));
                    if (options.crossDevice) {
                        throw Object.assign(new Error('Cross-device move'), { code: 'EXDEV' });
                    }
                    files.set(to, files.get(from)!);
                    files.delete(from);
                },
            },
        },
        './openscad': {
            exportOpenSCAD: async (_source: string, format: string, _trace: unknown, _token: unknown, exportOptions) =>
                convert(format, exportOptions),
            convertOpenSCADWithNodeWorker: async (_source: string, _trace: unknown, exportOptions) =>
                convert(exportOptions.outputFormat, exportOptions),
        },
        './openscadPartPattern': loadModule('openscadPartPattern', {}),
        './openscadOutputDirectory': loadModule('openscadOutputDirectory', { path }),
    };
    const exports = loadModule('openscadExport', mocks);
    exports.registerOpenSCADExportCommands({ subscriptions: [] }, {
        appendLine: (message: string) => logs.push(message),
    });
    const withProfile = options.withProfile ?? (options.profiles !== undefined || options.json !== undefined);
    const command = withProfile ? 'urdf-editor.exportScadPartsWithProfile' : 'urdf-editor.exportScadParts';
    for (run = 1; run <= (options.runs ?? 1); run++) {
        await commands.get(command)!({ fsPath: sourcePath }, options.parameterConfiguration);
    }
    const outputPaths = [...files.keys()].filter(filename => /\.(stl|svg)$/.test(filename)).sort();
    const outputs = outputPaths.map(filename => path.basename(filename)).sort();
    const outputContents = outputPaths.map(filename => files.get(filename)!);
    return {
        calls, outputs, outputContents, outputPaths, pickerLabels, errors, messages, logs,
        progress, progressTitles, directories, fileDialogs,
    };
}

test('All exports every profile and part with sanitized prefixes and format fallback', async () => {
    const result = await exportParts({
        profiles: { 'Small / robot:*?': { size: '10', part: 'saved' }, 'Large robot': { size: '20' } },
        fail: (profile, part, format) =>
            profile === 'Small / robot:*?' && part === 'assembly' && format === 'stl',
    });
    assert.deepEqual(result.pickerLabels, [['All', 'Small / robot:*?', 'Large robot']]);
    assert.deepEqual(result.outputs, [
        'Large robot.robot.assembly.stl',
        'Large robot.robot.front_panel_2d.svg',
        'Small _ robot.robot.assembly.svg',
        'Small _ robot.robot.front_panel_2d.svg',
    ]);
    assert.equal(result.calls.length, 5);
    assert.deepEqual([...new Set(result.calls.map(call => call.profile))], ['Small / robot:*?', 'Large robot']);
    assert.deepEqual(result.calls[0].parameters, { size: '10', part: 'assembly' });
    assert.deepEqual(result.calls[3].parameters, { size: '20', part: 'assembly' });
    assert.equal(result.progressTitles.length, 1);
    assert.ok(result.progress.some(update => update.message.includes('Large robot:')));
    assert.deepEqual(result.errors, []);
});

test('selecting one profile exports only that profile with its prefix', async () => {
    const result = await exportParts({ profiles: { Small: {}, Large: {} }, selection: 2 });
    assert.deepEqual(result.outputs, ['Large.robot.assembly.stl', 'Large.robot.front_panel_2d.svg']);
    assert.ok(result.calls.every(call => call.profile === 'Large'));
});

test('one parameter set skips the picker and still prefixes output files', async () => {
    const result = await exportParts({ profiles: { Small: {} } });
    assert.deepEqual(result.outputs, ['Small.robot.assembly.stl', 'Small.robot.front_panel_2d.svg']);
    assert.deepEqual(result.pickerLabels, []);
});

test('Explorer selection arguments still prompt for a profile file', async () => {
    for (const selection of [[], [{ fsPath: path.resolve('workspace', 'models', 'robot.scad') }]]) {
        const result = await exportParts({
            profiles: { Small: { size: 10 } },
            parameterConfiguration: selection,
        });
        assert.deepEqual(result.errors, []);
        assert.equal(result.fileDialogs, 1);
        assert.deepEqual(result.outputs, ['Small.robot.assembly.stl', 'Small.robot.front_panel_2d.svg']);
        assert.ok(result.calls.every(call => call.profile === 'Small' && call.parameters.size === 10));
    }
});

test('customizer exports all parts with its current selected profile without prompting', async () => {
    const result = await exportParts({
        withProfile: true,
        parameterConfiguration: {
            jsonContent: JSON.stringify({
                fileFormatVersion: '1',
                parameterSets: { Small: { size: 10 }, 'Large / robot': { size: 25, part: 'saved' } },
            }),
            parameterSetName: 'Large / robot',
        },
    });
    assert.deepEqual(result.outputs, ['Large _ robot.robot.assembly.stl', 'Large _ robot.robot.front_panel_2d.svg']);
    assert.ok(result.calls.every(call => call.profile === 'Large / robot' && call.parameters.size === 25));
    assert.deepEqual(result.calls.map(call => call.part), ['assembly', 'front_panel_2d']);
    assert.equal(result.fileDialogs, 0);
    assert.deepEqual(result.pickerLabels, []);
    assert.deepEqual(result.errors, []);
});

test('customizer rejects an invalid or missing selected profile instead of exporting defaults', async () => {
    for (const jsonContent of ['{', JSON.stringify({ fileFormatVersion: '1', parameterSets: { Default: {} } })]) {
        const result = await exportParts({
            withProfile: true,
            parameterConfiguration: { jsonContent, parameterSetName: 'Missing' },
        });
        assert.deepEqual(result.calls, []);
        assert.equal(result.fileDialogs, 0);
        assert.match(result.errors[0], /^Failed to export parts with profile:/);
    }
});

test('customizer export targets its preview resource and forwards the current profile', async () => {
    const calls: unknown[][] = [];
    const previewModule = loadModule('preview', {
        vscode: { commands: { executeCommand: async (...args: unknown[]) => calls.push(args) } },
        path, fs, os: {}, console: {}, './utils': {}, './openscad': {},
    });
    const preview = Object.create(previewModule.default.prototype);
    const resource = { fsPath: path.resolve('workspace', 'models', 'robot.scad') };
    preview._resource = resource;
    preview._disposables = [];
    let receiveMessage: Function = () => assert.fail('No webview message listener registered');
    preview._setWebviewMessageListener({
        onDidReceiveMessage: (listener: Function) => { receiveMessage = listener; },
    });
    const configuration = {
        jsonContent: JSON.stringify({ fileFormatVersion: '1', parameterSets: { Default: { size: 25 } } }),
        parameterSetName: 'Default',
    };
    await receiveMessage({ command: 'openscadCustomizerExport', ...configuration });
    assert.equal(calls[0][0], 'urdf-editor.exportScadPartsWithProfile');
    assert.equal(calls[0][1], resource);
    assert.equal(JSON.stringify(calls[0][2]), JSON.stringify(configuration));
});

test('sanitized profile collisions, reserved names, and dot-only names remain distinct and safe', async () => {
    const result = await exportParts({
        profiles: { 'A/B': {}, 'a:b': {}, 'A_B_2': {}, 'CON': {}, '...': {}, '???': {}, 'All': {} },
    });
    const prefixes = ['A_B', 'a_b_2', 'A_B_2_2', '_CON', 'profile', 'profile_2', 'All'];
    assert.deepEqual(result.outputs, prefixes.flatMap(prefix => [
        `${prefix}.robot.assembly.stl`, `${prefix}.robot.front_panel_2d.svg`,
    ]).sort());
    assert.equal(new Set(result.outputs.map(filename => filename.toLowerCase())).size, 14);
});

test('ordinary Export Parts keeps its filenames and does not prompt for profiles', async () => {
    const result = await exportParts({ profiles: { Small: {}, Large: {} }, withProfile: false });
    assert.deepEqual(result.outputs, ['robot.assembly.stl', 'robot.front_panel_2d.svg']);
    assert.deepEqual(result.pickerLabels, []);
    assert.ok(result.calls.every(call => call.profile === undefined));
    assert.equal(result.fileDialogs, 0);
});

test('selecting a colliding profile alone uses the same prefix as exporting All', async () => {
    const result = await exportParts({ profiles: { 'A/B': {}, 'a:b': {} }, selection: 2 });
    assert.deepEqual(result.outputs, ['a_b_2.robot.assembly.stl', 'a_b_2.robot.front_panel_2d.svg']);
});

test('re-exporting overwrites the same files, including profiles with colliding sanitized names', async () => {
    for (const profiles of [undefined, { 'A/B': {}, 'a:b': {} }]) {
        const result = await exportParts({ profiles, runs: 2 });
        const prefixes = profiles ? ['A_B.', 'a_b_2.'] : [''];
        assert.deepEqual(result.outputs, prefixes.flatMap(prefix => [
            `${prefix}robot.assembly.stl`, `${prefix}robot.front_panel_2d.svg`,
        ]).sort());
        assert.ok(result.outputContents.every(content => JSON.parse(content).run === 2));
        assert.deepEqual(result.errors, []);
    }
});

test('cancelling profile selection performs no exports', async () => {
    const result = await exportParts({ profiles: { Small: {}, Large: {} }, selection: 'cancel' });
    assert.deepEqual(result.calls, []);
    assert.deepEqual(result.outputs, []);
    assert.deepEqual(result.messages, []);
    assert.deepEqual(result.errors, []);
});

test('cancelling the profile file dialog performs no exports', async () => {
    const result = await exportParts({ withProfile: true, cancelFileDialog: true });
    assert.deepEqual(result.calls, []);
    assert.deepEqual(result.pickerLabels, []);
    assert.deepEqual(result.errors, []);
});

test('malformed profile files report an error instead of exporting defaults', async () => {
    for (const json of ['{', '{"parameterSets": []}']) {
        const result = await exportParts({ json });
        assert.deepEqual(result.calls, []);
        assert.match(result.errors[0], /^Failed to export parts with profile:/);
    }
});

test('cancellation stops before the next part or profile', async () => {
    const result = await exportParts({ profiles: { Small: {}, Large: {} }, cancelAfter: 1 });
    assert.equal(result.calls.length, 1);
    assert.deepEqual(result.messages, []);
    assert.deepEqual(result.errors, []);
});

test('a failed part identifies its profile and does not prevent subsequent profiles', async () => {
    const result = await exportParts({
        profiles: { Small: {}, Large: {} },
        fail: (profile, part) => profile === 'Small' && part === 'assembly',
    });
    assert.equal(result.outputs.length, 3);
    assert.match(result.messages[0], /Exported 3 part file\(s\)\. Failed: Small: assembly/);
});

test('All preserves the configured output directory and cross-device overwrite behavior', async () => {
    const result = await exportParts({
        profiles: { Small: {}, Large: {} },
        outputDirectory: 'build/parts',
        crossDevice: true,
        runs: 2,
    });
    const directory = path.resolve('workspace', 'build', 'parts');
    assert.equal(result.outputs.length, 4);
    assert.ok(result.outputPaths.every(filename => path.dirname(filename) === directory));
    assert.ok(result.outputContents.every(content => JSON.parse(content).run === 2));
    assert.deepEqual(result.directories, [directory, directory]);
    assert.deepEqual(result.errors, []);
});

test('All expands MxN patterns independently for each profile', async () => {
    const available: Record<string, string[]> = {
        Small: ['tile_0x0'],
        Large: ['tile_0x0', 'tile_0x1', 'tile_1x0'],
    };
    const result = await exportParts({
        profiles: { Small: {}, Large: {} },
        sourceText: 'part = "tile_MxN"; // [tile_MxN]',
        fail: (profile, part) => !available[profile!].includes(part),
    });
    assert.deepEqual(result.outputs, [
        'Large.robot.tile_0x0.stl',
        'Large.robot.tile_0x1.stl',
        'Large.robot.tile_1x0.stl',
        'Small.robot.tile_0x0.stl',
    ]);
    assert.deepEqual(result.errors, []);
});
