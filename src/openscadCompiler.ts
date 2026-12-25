import { promises as fs } from 'fs';
import * as path from 'path';
import { pathToFileURL } from 'url';
import type { OpenSCADValidationResult } from './openscad';

interface OpenSCADRuntime {
    FS: {
        mkdirTree(directory: string): void;
        writeFile(filename: string, content: string): void;
        analyzePath(filename: string): { exists: boolean };
        readFile(filename: string, options: { encoding: 'utf8' }): string;
    };
    callMain(args: string[]): number;
}

type OpenSCADFactory = (options: {
    noInitialRun: boolean;
    wasmBinary: Uint8Array;
    printErr: (text: string) => void;
}) => Promise<OpenSCADRuntime>;

async function stageSources(runtime: OpenSCADRuntime, filename: string, content: string): Promise<string> {
    const root = path.parse(filename).root;
    const pending = new Map([[filename, content]]);
    const visited = new Set([filename]);
    const virtualPath = (file: string) => `/sources/${path.relative(root, file).split(path.sep).join('/')}`;

    for (const [file, source] of pending) {
        const target = virtualPath(file);
        runtime.FS.mkdirTree(path.posix.dirname(target));
        runtime.FS.writeFile(target, source);

        // Ignore directives inside comments and strings; stage only referenced files.
        const tokens = /\/\/[^\r\n]*|\/\*[\s\S]*?(?:\*\/|$)|"(?:\\[\s\S]|[^"\\])*(?:"|\\?$)|\b(?:include|use)\s*<([^>]+)>/g;
        for (const [, reference] of source.matchAll(tokens)) {
            if (!reference || path.isAbsolute(reference) || path.extname(reference).toLowerCase() !== '.scad') {
                continue;
            }
            const dependency = path.resolve(path.dirname(file), reference);
            if (path.parse(dependency).root !== root || visited.has(dependency)) {
                continue;
            }
            visited.add(dependency);
            try {
                pending.set(dependency, await fs.readFile(dependency, 'utf8'));
            } catch (error) {
                if (!(error instanceof Error) || !('code' in error) || !['ENOENT', 'ENOTDIR'].includes(String(error.code))) {
                    throw error;
                }
                // Let OpenSCAD report missing files at the directive.
            }
        }
    }
    return virtualPath(filename);
}

export async function compileOpenSCAD(
    wasmDirectory: string,
    content: string,
    filename: string
): Promise<OpenSCADValidationResult> {
    const runtimeUrl = pathToFileURL(path.join(wasmDirectory, 'openscad.wasm.js')).href;
    const { default: createRuntime }: { default: OpenSCADFactory } = await import(/* webpackIgnore: true */ runtimeUrl);
    const stderr: string[] = [];
    const runtime = await createRuntime({
        noInitialRun: true,
        wasmBinary: await fs.readFile(path.join(wasmDirectory, 'openscad.wasm')),
        printErr: message => stderr.push(message)
    });
    const input = await stageSources(runtime, path.resolve(filename), content);
    const output = '/output.echo';
    const exitCode = runtime.callMain([input, '-o', output]);

    // An echo export redirects parser diagnostics as well as echo() output.
    const echo = runtime.FS.analyzePath(output).exists
        ? runtime.FS.readFile(output, { encoding: 'utf8' })
        : '';
    const messages = new Set([...stderr, ...echo.split(/\r?\n/)].map(message =>
        message.trim().replace(` in file ${input}, line `, ' in file /input.scad, line ')
    ));
    const errors = [...messages].filter(message => message.startsWith('ERROR:'));
    const warnings = [...messages].filter(message => message.startsWith('WARNING:'));
    if (exitCode !== 0 && errors.length === 0) {
        errors.push(`OpenSCAD exited with code ${exitCode} without reporting an error location.`);
    }
    return { valid: exitCode === 0 && errors.length === 0, errors, warnings };
}
