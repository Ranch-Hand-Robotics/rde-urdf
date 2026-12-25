import * as vscode from 'vscode';
import { validateOpenSCAD } from './openscad';

const openingDelimiters = ['(', '[', '{'];
const closingDelimiters = [')', ']', '}'];

function findUnexpectedCloser(text: string) {
    const stack: string[] = [];
    // Skip comments, strings (including escapes), and include/use filenames.
    const tokens = /\/\/[^\r\n]*|\/\*[\s\S]*?(?:\*\/|$)|"(?:\\[\s\S]|[^"\\])*(?:"|\\?$)|\b(?:include|use)\s*<[^>]*>|[()[\]{}]/g;
    for (const match of text.matchAll(tokens)) {
        const token = match[0];
        if (openingDelimiters.includes(token)) {
            stack.push(token);
            continue;
        }
        const closingIndex = closingDelimiters.indexOf(token);
        if (closingIndex < 0) {
            continue;
        }
        const opener = stack.pop();
        if (opener !== openingDelimiters[closingIndex]) {
            const precedingLines = text.slice(0, match.index).split(/\r\n|\r|\n/);
            const expected = opener ? closingDelimiters[openingDelimiters.indexOf(opener)] : undefined;
            return {
                line: precedingLines.length - 1,
                column: precedingLines[precedingLines.length - 1].length,
                message: expected
                    ? `Unexpected "${token}"; expected "${expected}" to close "${opener}".`
                    : `Unexpected "${token}"; there is no matching "${openingDelimiters[closingIndex]}" to close.`
            };
        }
    }
}

/**
 * OpenSCAD Validation Provider
 * 
 * This module provides real-time validation for OpenSCAD files including:
 * - Syntax validation via OpenSCAD compiler
 * - Runtime error detection
 * - Warning messages from compilation
 */

export class OpenSCADValidationProvider {
    private diagnosticCollection: vscode.DiagnosticCollection;
    private validationTimeout: NodeJS.Timeout | null = null;
    private readonly VALIDATION_DELAY = 500; // ms - debounce rapid typing
    private trace: vscode.OutputChannel | undefined;

    constructor() {
        this.diagnosticCollection = vscode.languages.createDiagnosticCollection('openscad');
    }

    /**
     * Set the trace output channel for validation logging
     */
    public setTraceChannel(trace: vscode.OutputChannel): void {
        this.trace = trace;
    }

    /**
     * Validates an OpenSCAD document and updates diagnostics
     */
    public async validateDocument(document: vscode.TextDocument): Promise<void> {
        // Only validate OpenSCAD files
        if (!this.shouldValidate(document)) {
            return;
        }

        // Clear any pending validation
        if (this.validationTimeout) {
            clearTimeout(this.validationTimeout);
        }

        // Debounce validation to avoid excessive compilation on rapid typing
        this.validationTimeout = setTimeout(async () => {
            await this.performValidation(document);
        }, this.VALIDATION_DELAY);
    }

    /**
     * Performs the actual validation
     */
    private async performValidation(document: vscode.TextDocument): Promise<void> {
        const diagnostics: vscode.Diagnostic[] = [];
        const text = document.getText();
        
        try {
            const result = await validateOpenSCAD(document.uri.fsPath, text);
            for (const error of result.errors) {
                diagnostics.push(this.createDiagnostic(error, document, vscode.DiagnosticSeverity.Error, text));
            }
            for (const warning of result.warnings) {
                diagnostics.push(this.createDiagnostic(warning, document, vscode.DiagnosticSeverity.Warning));
            }
        } catch (error) {
            this.trace?.appendLine(`OpenSCAD validation failed: ${error instanceof Error ? error.message : String(error)}`);
            // If validation completely fails, show a general error
            const diagnostic = new vscode.Diagnostic(
                new vscode.Range(0, 0, 0, 1),
                `OpenSCAD validation failed: ${error instanceof Error ? error.message : String(error)}`,
                vscode.DiagnosticSeverity.Error
            );
            diagnostic.source = 'openscad';
            diagnostics.push(diagnostic);
        }

        // Update diagnostics
        this.diagnosticCollection.set(document.uri, diagnostics);
    }

    /**
     * Check if the document should be validated
     */
    private shouldValidate(document: vscode.TextDocument): boolean {
        const fileName = document.fileName.toLowerCase();
        return fileName.endsWith('.scad');
    }

    private createDiagnostic(
        report: string,
        document: vscode.TextDocument,
        severity: vscode.DiagnosticSeverity,
        sourceText?: string
    ): vscode.Diagnostic {
        let message = report.replace(/^(?:ERROR|WARNING):\s*/, '');
        const location = message.match(/\s+in file \/?input\.scad,\s*line\s+(\d+)(?:,\s*column\s+(\d+))?$/i);
        let range = new vscode.Range(0, 0, 0, 0);
        if (location) {
            message = message.slice(0, location.index).trimEnd();
            const reportedLine = Number(location[1]) - 1;
            let line = Math.max(0, Math.min(reportedLine, document.lineCount - 1));
            let lineText = document.lineAt(line).text;
            const closer = sourceText !== undefined && /^Parser error:\s*syntax error$/i.test(message)
                ? findUnexpectedCloser(sourceText)
                : undefined;
            if (closer && closer.line === reportedLine && (!location[2] || closer.column === Number(location[2]) - 1)) {
                range = new vscode.Range(closer.line, closer.column, closer.line, closer.column + 1);
                message = closer.message;
            } else if (reportedLine >= document.lineCount) {
                // OpenSCAD can report EOF beyond the last line. Mark the last source character.
                while (line > 0 && !lineText.trim()) {
                    lineText = document.lineAt(--line).text;
                }
                const end = lineText.trimEnd().length;
                range = new vscode.Range(line, Math.max(0, end - 1), line, end);
            } else {
                const start = location[2]
                    ? Math.max(0, Math.min(Number(location[2]) - 1, lineText.length - 1))
                    : lineText.length - lineText.trimStart().length;
                const end = location[2] ? Math.min(start + 1, lineText.length) : lineText.trimEnd().length;
                range = new vscode.Range(line, start, line, Math.max(start, end));
            }
        }

        const diagnostic = new vscode.Diagnostic(
            range,
            message,
            severity
        );
        diagnostic.source = 'openscad';
        
        return diagnostic;
    }

    /**
     * Clear diagnostics for a document
     */
    public clearDiagnostics(document: vscode.TextDocument): void {
        this.diagnosticCollection.delete(document.uri);
    }

    /**
     * Clear all diagnostics
     */
    public clearAll(): void {
        this.diagnosticCollection.clear();
    }

    /**
     * Dispose of the diagnostic collection and clear timeouts
     */
    public dispose(): void {
        if (this.validationTimeout) {
            clearTimeout(this.validationTimeout);
        }
        this.diagnosticCollection.dispose();
    }
}
