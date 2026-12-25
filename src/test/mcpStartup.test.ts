import * as assert from 'node:assert/strict';
import * as fs from 'node:fs';
import { createRequire } from 'node:module';
import { createServer } from 'node:net';
import { test } from 'node:test';
import { runInNewContext } from 'node:vm';
import * as ts from 'typescript';

test('MCP retries an occupied port and serves requests on the bound port', async () => {
    const require = createRequire(import.meta.url);
    const source = fs.readFileSync(new URL('../mcp.ts', import.meta.url), 'utf8');
    const { outputText } = ts.transpileModule(source, {
        compilerOptions: { module: ts.ModuleKind.CommonJS, target: ts.ScriptTarget.ES2020, esModuleInterop: true },
    });
    const exports = {} as typeof import('../mcp');
    const trace: string[] = [];
    runInNewContext(outputText, {
        exports,
        Error,
        require: (id: string) => {
            if (id === './extension') {
                return { tracing: { appendLine: (message: string) => trace.push(message) } };
            }
            return id === 'vscode' || id === './openscad' ? {} : require(id);
        },
    });

    const blocker = createServer();
    await new Promise<void>((resolve, reject) => {
        blocker.once('error', reject);
        blocker.listen(0, resolve);
    });
    const address = blocker.address();
    assert.ok(address && typeof address === 'object');
    const server = new exports.UrdfMcpServer(address.port);
    try {
        await server.start();
        const status = server.getStatus();
        assert.equal(status.isRunning, true);
        assert.ok(status.port > address.port && status.port <= address.port + 99);
        const url = `http://localhost:${status.port}/mcp`;
        assert.ok(trace.includes(`URDF MCP Server started at ${url}`));
        const response = await fetch(url);
        assert.equal(response.status, 400);
        assert.equal(await response.text(), 'Invalid or missing session ID');
    } finally {
        await Promise.all([
            server.stop(),
            new Promise<void>((resolve, reject) => blocker.close(error => error ? reject(error) : resolve())),
        ]);
    }
});
