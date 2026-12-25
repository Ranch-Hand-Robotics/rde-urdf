import * as assert from 'node:assert/strict';
import * as fs from 'node:fs';
import { createRequire } from 'node:module';
import * as path from 'node:path';
import { test } from 'node:test';
import { runInNewContext } from 'node:vm';
import * as ts from 'typescript';

test('Xacro hover reads saved arguments and environment for direct references and included properties', async () => {
    const require = createRequire(import.meta.url);
    const root = path.resolve('workspace');
    const robot = path.join(root, 'robot.xacro');
    const included = path.join(root, 'common.xacro');
    const configPath = path.join(root, '.vscode', 'xacro.json');
    const lines = [
        '<xacro:include filename="common.xacro"/>',
        '<xacro:arg default="0.5" name="width"/>',
        '<box size="$(arg width) ${depth} $(arg scale)"/>',
        '<link name="$(env RDE_TEST_PREFIX)_$(optenv RDE_TEST_MISSING default)"/>',
    ];
    let settings: import('../xacroConfig').XacroConfig = {
        version: '1.0.0',
        '${workspaceFolder}/robot.xacro': { args: { width: 2, scale: 0 }, env: { RDE_TEST_PREFIX: 'configured' } },
    };
    const toDocument = (filename: string, text: string[]) => ({
        uri: { fsPath: filename },
        lineCount: text.length,
        lineAt: (index: number) => ({ text: text[index] }),
        getText: () => text.join('\n'),
    });
    class MarkdownString {
        value = '';
        constructor(value = '') { this.value = value; }
        appendMarkdown(value: string) { this.value += value; }
        appendCodeblock(value: string) { this.value += `\`\`\`\n${value}\n\`\`\``; }
    }
    const vscode = {
        workspace: {
            workspaceFolders: [{ uri: { fsPath: root } }],
            openTextDocument: async (filename: string) => {
                assert.equal(filename, included);
                return toDocument(included, ['<xacro:property name="depth" value="$(arg width)"/>']);
            },
        },
        MarkdownString,
        Hover: class {
            contents: MarkdownString;
            constructor(contents: MarkdownString) { this.contents = contents; }
        },
        Range: class {},
    };
    function load<T>(name: string, extra: Record<string, unknown> = {}): T {
        const source = fs.readFileSync(new URL(`../${name}.ts`, import.meta.url), 'utf8');
        const { outputText } = ts.transpileModule(source, {
            compilerOptions: { module: ts.ModuleKind.CommonJS, target: ts.ScriptTarget.ES2022 },
        });
        const exports = {};
        runInNewContext(outputText, {
            exports,
            process: { env: { RDE_TEST_PREFIX: 'process' } },
            require: (id: string) => ({
                vscode,
                fs: {
                    existsSync: (filename: string) => filename === configPath || filename === included,
                    readFileSync: (filename: string) => {
                        assert.equal(filename, configPath);
                        return JSON.stringify(settings);
                    },
                },
                './extension': { tracing: { appendLine() {} } },
                ...extra,
            })[id] ?? require(id),
        });
        return exports as T;
    }
    const { URDFXacroHoverProvider } = load<typeof import('../urdfXacroCompletion')>('urdfXacroCompletion', {
        './xacroConfig': load('xacroConfig'),
    });
    const hover = new URDFXacroHoverProvider();
    const document = toDocument(robot, lines);
    async function check(line: number, reference: string, value: string, usesConfig = false) {
        const result = await Reflect.apply(hover.provideHover, hover, [
            document, { line, character: lines[line].indexOf(reference) + 2 }, { isCancellationRequested: false },
        ]);
        assert.ok(result?.contents.value.includes(`\`\`\`\n${value}\n\`\`\``));
        assert.equal(result.contents.value.includes('Uses overrides from `.vscode/xacro.json`'), usesConfig);
        return result.contents.value;
    }
    await check(2, '$(arg width)', '2', true);
    assert.match(await check(2, '${depth}', '2', true), /Defined in: common\.xacro/);
    await check(2, '$(arg scale)', '0', true);
    await check(3, '$(env RDE_TEST_PREFIX)', 'configured', true);
    await check(3, '$(optenv RDE_TEST_MISSING default)', 'default');
    settings = { ...settings, '${workspaceFolder}/robot.xacro': { args: { width: 3 }, env: { RDE_TEST_PREFIX: '' } } };
    await check(2, '$(arg width)', '3', true);
    await check(3, '$(env RDE_TEST_PREFIX)', 'process');
    settings = { ...settings, '${workspaceFolder}/robot.xacro': {} };
    await check(2, '$(arg width)', '0.5');
});
