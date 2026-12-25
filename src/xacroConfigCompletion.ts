import { createScanner, findNodeAtLocation, getLocation, parseTree, SyntaxKind } from 'jsonc-parser';
import { Minimatch } from 'minimatch';
import * as path from 'path';
import * as vscode from 'vscode';
import { tracing } from './extension';
import { detectArgumentsAndEnv } from './xacroConfig';

function getKeyInsertion(text: string, offset: number): { depth: number; comma: string } | undefined {
    const scanner = createScanner(text);
    let depth = 0;
    let previous: SyntaxKind | undefined;
    let next: SyntaxKind;
    while ((next = scanner.scan()) !== SyntaxKind.EOF) {
        if (next === SyntaxKind.Trivia || next === SyntaxKind.LineBreakTrivia) {
            continue;
        }
        const isComment = next === SyntaxKind.LineCommentTrivia || next === SyntaxKind.BlockCommentTrivia;
        if (scanner.getTokenOffset() >= offset) {
            if (isComment) {
                continue;
            }
            break;
        }
        if (scanner.getPosition() > offset ||
            (next === SyntaxKind.LineCommentTrivia && scanner.getPosition() === offset)) {
            return;
        }
        if (isComment) {
            continue;
        }
        if (previous === undefined && next !== SyntaxKind.OpenBraceToken) {
            return;
        }
        if (next === SyntaxKind.OpenBraceToken || next === SyntaxKind.OpenBracketToken) {
            depth++;
        } else if (next === SyntaxKind.CloseBraceToken || next === SyntaxKind.CloseBracketToken) {
            depth--;
        }
        previous = next;
    }
    if ((previous !== SyntaxKind.OpenBraceToken && previous !== SyntaxKind.CommaToken) ||
        (next !== SyntaxKind.StringLiteral && next !== SyntaxKind.CloseBraceToken && next !== SyntaxKind.EOF)) {
        return;
    }

    return { depth, comma: next === SyntaxKind.StringLiteral ? ',' : '' };
}

export async function provideXacroConfigCompletion(
    document: vscode.TextDocument,
    position: vscode.Position,
): Promise<vscode.CompletionItem[]> {
    const text = document.getText();
    const offset = document.offsetAt(position);
    const insertion = getKeyInsertion(text, offset);
    if (!insertion) {
        return [];
    }

    const { depth, comma } = insertion;
    const range = new vscode.Range(position, position);
    if (depth === 1) {
        const item = new vscode.CompletionItem('New Xacro file entry', vscode.CompletionItemKind.Snippet);
        item.range = range;
        item.insertText = new vscode.SnippetString('"${1:robot.xacro}": {\n\t"args": {$2},\n\t"env": {$3}\n}' + comma + '$0');
        return [item];
    }
    if (depth !== 3) {
        return [];
    }

    const [file, section] = getLocation(text, offset).path;
    if (typeof file !== 'string' || (section !== 'args' && section !== 'env')) {
        return [];
    }
    const workspaceRoot = path.dirname(path.dirname(document.uri.fsPath));
    const filePath = file.replace(/\$\{workspaceFolder\}/g, () => workspaceRoot).replace(/\\/g, '/');
    if (path.extname(filePath).toLowerCase() !== '.xacro' || new Minimatch(filePath, { magicalBraces: true }).hasMagic()) {
        return [];
    }

    let model: vscode.TextDocument;
    try {
        model = await vscode.workspace.openTextDocument(vscode.Uri.file(path.resolve(workspaceRoot, filePath)));
    } catch (error) {
        tracing.appendLine(`Could not read Xacro file for parameter suggestions: ${error instanceof Error ? error.message : String(error)}`);
        return [];
    }

    const { argNames, envNames, argDefaults, envDefaults } = detectArgumentsAndEnv(model.getText());
    const root = parseTree(text);
    const properties = root && findNodeAtLocation(root, [file, section]);
    const configuredNames = new Set(properties?.children?.map(property => property.children?.[0]?.value));
    const [names, defaults] = section === 'args' ? [argNames, argDefaults] : [envNames, envDefaults];
    return names.filter(name => !configuredNames.has(name)).map(name => {
        const item = new vscode.CompletionItem(name, vscode.CompletionItemKind.Property);
        item.range = range;
        const value = defaults.get(name);
        const snippet = new vscode.SnippetString().appendText(`${JSON.stringify(name)}: "`);
        if (value && !/\$\(|\$\{|&/.test(value)) {
            snippet.appendPlaceholder(JSON.stringify(value).slice(1, -1));
        } else {
            snippet.appendTabstop();
        }
        item.insertText = snippet.appendText('"' + comma).appendTabstop(0);
        return item;
    });
}
