import * as assert from 'node:assert/strict';
import * as fs from 'node:fs';
import { createRequire } from 'node:module';
import { createServer } from 'node:net';
import { test } from 'node:test';
import { runInNewContext } from 'node:vm';
import { Client } from '@modelcontextprotocol/sdk/client/index.js';
import { StreamableHTTPClientTransport } from '@modelcontextprotocol/sdk/client/streamableHttp.js';
import * as ts from 'typescript';

async function withServer(check: (url: string, trace: string[], preferredPort: number) => Promise<void>) {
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
        await check(`http://localhost:${status.port}/mcp`, trace, address.port);
    } finally {
        await Promise.all([
            server.stop(),
            new Promise<void>((resolve, reject) => blocker.close(error => error ? reject(error) : resolve())),
        ]);
    }
}

test('MCP retries an occupied port and serves requests on the bound port', () =>
    withServer(async (url, trace, preferredPort) => {
        const port = Number(new URL(url).port);
        assert.ok(port > preferredPort && port <= preferredPort + 99);
        assert.ok(trace.includes(`URDF MCP Server started at ${url}`));
        const response = await fetch(url);
        assert.equal(response.status, 400);
        assert.equal(await response.text(), 'Invalid or missing session ID');
    }));

test('MCP clients can initialize concurrently and reconnect independently', () =>
    withServer(async url => {
        const clients: Client[] = [];
        const connect = async (name: string) => {
            const client = new Client({ name, version: '1.0.0' });
            clients.push(client);
            const transport = new StreamableHTTPClientTransport(new URL(url));
            await client.connect(transport);
            assert.ok(transport.sessionId);
            return { client, transport };
        };
        try {
            const [first, second] = await Promise.all([connect('first'), connect('second')]);
            assert.notEqual(first.transport.sessionId, second.transport.sessionId);
            const names = async (client: Client) => (await client.listTools()).tools.map(tool => tool.name).sort();
            const expected = await names(first.client);
            assert.ok(expected.includes('take_screenshot'));
            assert.deepEqual(await names(second.client), expected);

            await first.transport.terminateSession();
            await first.client.close();
            const replacement = await connect('first');
            assert.deepEqual(await names(replacement.client), expected);
            assert.deepEqual(await names(second.client), expected);
        } finally {
            await Promise.all(clients.map(client => client.close()));
        }
    }));
