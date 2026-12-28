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

function virtualPath(file: string): string {
    const root = path.parse(file).root;
    return `/sources/${encodeURIComponent(root)}/${file.slice(root.length).split(path.sep).join('/')}`;
}

async function stageSources(runtime: OpenSCADRuntime, filename: string, content: string, libraryPaths: string[]): Promise<string> {
    const pending = new Map([[filename, content]]);

    for (const [file, source] of pending) {
        const target = virtualPath(file);
        runtime.FS.mkdirTree(path.posix.dirname(target));
        const directory = path.dirname(file);
        const searchPaths = new Set([directory, ...libraryPaths]);
        let staged = '';
        let offset = 0;

        // Ignore directives inside comments and strings; stage only referenced files.
        const tokens = /\/\/[^\r\n]*|\/\*[\s\S]*?(?:\*\/|$)|"(?:\\[\s\S]|[^"\\])*(?:"|\\?$)|\b(?:include|use)\s*<([^>]+)>/g;
        for (const match of source.matchAll(tokens)) {
            const reference = match[1];
            if (!reference || path.isAbsolute(reference) || path.extname(reference).toLowerCase() !== '.scad') {
                continue;
            }
            for (const base of searchPaths) {
                const dependency = path.resolve(base, reference);
                if (!pending.has(dependency)) {
                    try {
                        pending.set(dependency, await fs.readFile(dependency, 'utf8'));
                    } catch (error) {
                        if (error instanceof Error && 'code' in error && (error.code === 'ENOENT' || error.code === 'ENOTDIR')) {
                            continue;
                        }
                        throw error;
                    }
                }
                // The WASM compiler cannot see host library roots. Redirect only resolved
                // library references, leaving missing directives intact for diagnostics.
                if (base !== directory) {
                    const start = match.index + match[0].indexOf('<') + 1;
                    staged += source.slice(offset, start) + virtualPath(dependency);
                    offset = start + reference.length;
                }
                break;
            }
        }
        runtime.FS.writeFile(target, staged + source.slice(offset));
    }
    return virtualPath(filename);
}

export async function compileOpenSCAD(
    wasmDirectory: string,
    content: string,
    filename: string,
    libraryPaths: string[] = []
): Promise<OpenSCADValidationResult> {
    const runtimeUrl = pathToFileURL(path.join(wasmDirectory, 'openscad.wasm.js')).href;
    const { default: createRuntime }: { default: OpenSCADFactory } = await import(/* webpackIgnore: true */ runtimeUrl);
    const stderr: string[] = [];
    const runtime = await createRuntime({
        noInitialRun: true,
        wasmBinary: await fs.readFile(path.join(wasmDirectory, 'openscad.wasm')),
        printErr: message => stderr.push(message)
    });
    const input = await stageSources(runtime, path.resolve(filename), content, libraryPaths);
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
