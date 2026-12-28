// Copyright (c) Microsoft Corporation. All rights reserved.
// Licensed under the MIT License.
// Additional features added by PolyHobbyist

import * as vscode from 'vscode';
import * as path from 'path';
import * as util from './utils';
import { trace } from 'console';
import * as fs from 'fs';
import * as os from 'os';
import {
    convertOpenSCADWithNodeWorker,
    getOpenSCADLibraryOptions,
    isOpenSCADFile,
    OpenSCADParameterConfiguration,
    OpenSCADCustomizerParseResult,
    OpenSCADCustomizerValue,
    parseOpenSCADCustomizerVariables
} from './openscad';

const OPENSCAD_EMPTY_OUTPUT_MESSAGE = 'did not generate valid output';

export function isOpenSCADEmptyOutput(logLines: string[]): boolean {
    return logLines.some(line =>
        `${line ?? ''}`.toLowerCase().includes(OPENSCAD_EMPTY_OUTPUT_MESSAGE)
    );
}

export default class URDFPreview 
{
    private _resource: vscode.Uri;
    private _processing: boolean;
    private _refreshPending: boolean = false;
    private  _context: vscode.ExtensionContext;
    private _disposables: vscode.Disposable[] = [];
    private _urdfEditor: vscode.TextEditor | null = null;
    _webview: vscode.WebviewPanel | undefined = undefined;
    private _trace: vscode.OutputChannel;
    private _convertedSTLPath: string | undefined = undefined;
    private _scadParameterOverrides: Record<string, OpenSCADCustomizerValue> = {};
    private _scadParameterConfiguration: OpenSCADParameterConfiguration | undefined = undefined;
    private _scadCustomizerParseResult: OpenSCADCustomizerParseResult | undefined = undefined;
    private _autoPreviewCustomizer: boolean = true;
    private _lastOpenSCADWorkerLogLines: string[] = [];

    private _pendingScreenshots: Array<{
        width: number;
        height: number;
        resolve: (value: string) => void;
        reject: (reason?: any) => void;
    }> = [];

    public get state() {
        return {
            resource: this.resource.toString(),
            previewFile: this.resource.fsPath,
            scadParameterOverrides: this._scadParameterOverrides,
            scadParameterConfiguration: this._scadParameterConfiguration,
            autoPreviewCustomizer: this._autoPreviewCustomizer
        };
    }

    public static async create(
        context: vscode.ExtensionContext,
        resource: vscode.Uri,
        trace: vscode.OutputChannel
        ) : Promise<URDFPreview>
    {

        var paths : vscode.Uri[] = [];

        // Create paths from workspace folders to vscode uri, and add extensions
        var workspaceFolders = vscode.workspace.workspaceFolders;
        if (workspaceFolders) {
            workspaceFolders.forEach((folder) => {
                paths.push(vscode.Uri.file(folder.uri.fsPath));
            });
        } else {
            // Single-file mode: add the open file's directory
            if (resource && resource.fsPath) {
                paths.push(vscode.Uri.file(path.dirname(resource.fsPath)));
            }
        }

        paths.push(vscode.Uri.file(path.join(context.extensionPath, 'dist')));
        paths.push(vscode.Uri.file(path.join(context.extensionPath, 'node_modules/@polyhobbyist/babylon_ros/dist')));
        paths.push(vscode.Uri.file(path.join(context.extensionPath, 'node_modules/babylonjs')));

        const splitDirection = vscode.workspace.getConfiguration('urdf-editor', resource)
            .get<string>('PreviewSplitDirection', 'horizontal');
        await vscode.commands.executeCommand(splitDirection === 'horizontal'
            ? 'workbench.action.newGroupBelow'
            : 'workbench.action.newGroupRight');

        // Create and show a new webview
        var editor = vscode.window.createWebviewPanel(
            'urdfPreview_standalone', // Identifies the type of the webview. Used internally
            'URDF Preview', // Title of the panel displayed to the user
            vscode.ViewColumn.Active,
            { 
                enableScripts: true,
                retainContextWhenHidden: true,
                localResourceRoots: paths
            }
        );

        return new URDFPreview(editor, context, resource, trace);
    }

    public takeScreenshot(width: number, height: number, timeoutMs: number = 30000): Promise<string> {
        return new Promise((resolve, reject) => {
            if (!this._webview) {
                reject('Webview is not initialized');
                return;
            }

            // Set up timeout to prevent infinite hangs
            const timeoutHandle = setTimeout(() => {
                // Find and remove this pending screenshot
                const index = this._pendingScreenshots.findIndex(
                    p => p.width === width && p.height === height
                );
                if (index !== -1) {
                    this._pendingScreenshots.splice(index, 1);
                }
                
                reject(new Error(`Screenshot timed out after ${timeoutMs}ms. The file may have rendering errors.`));
            }, timeoutMs);

            this._pendingScreenshots.push({
                width,
                height,
                resolve: (value: string) => {
                    clearTimeout(timeoutHandle);
                    resolve(value);
                },
                reject: (reason?: any) => {
                    clearTimeout(timeoutHandle);
                    reject(reason);
                }
            });

            this._webview.webview.postMessage({
                command: 'takeScreenshot',
                width,
                height
            });
        });
    }

    private constructor(
        webview: vscode.WebviewPanel,
        context: vscode.ExtensionContext,
        resource: vscode.Uri,
        trace: vscode.OutputChannel
    )
    {
        this._webview = webview;
        this._context = context;
        this._resource = resource;
        this._trace = trace;
        this._processing = false;

        let subscriptions: vscode.Disposable[] = [];

            // Set an event listener to listen for messages passed from the webview context
        this._setWebviewMessageListener(this._webview.webview);

        this._webview.webview.html = this._getWebviewContent(this._webview.webview, context.extensionUri);

        this._webview.onDidDispose(() => {
            this.dispose();
        }, null, this._context.subscriptions);        

        vscode.workspace.onDidChangeConfiguration(event => {
            this.updateColors();
            if (event.affectsConfiguration('urdf-editor.OpenSCADCustomizerEnabled')) {
                this.refresh();
            }
        }, this, this._context.subscriptions);

        this.updateColors();

        this._disposables = subscriptions;
    }

    // Convert OpenSCAD file using worker process to avoid blocking extension host
    private async convertOpenSCAD(scadFilePath: string): Promise<string | null> {
        const libraryOptions = getOpenSCADLibraryOptions(scadFilePath);

        this._lastOpenSCADWorkerLogLines = [];
        const traceProxy = {
            appendLine: (line: string) => {
                const text = `${line ?? ''}`;
                this._lastOpenSCADWorkerLogLines.push(text);
                this._trace.appendLine(text);
            },
            append: (text: string) => {
                const value = `${text ?? ''}`;
                this._lastOpenSCADWorkerLogLines.push(value);
                this._trace.append(value);
            }
        };

        const result = await convertOpenSCADWithNodeWorker(
            scadFilePath,
            traceProxy,
            {
                timeout: 60000,           // 1 minute timeout for fast feedback
                ...libraryOptions,
                parameterOverrides: this._scadParameterOverrides,
                parameterConfiguration: this._scadParameterConfiguration,
                outputFormat: 'glb'
            }
        );

        // Keep only the latest chunk to avoid unbounded growth.
        if (this._lastOpenSCADWorkerLogLines.length > 400) {
            this._lastOpenSCADWorkerLogLines = this._lastOpenSCADWorkerLogLines.slice(-400);
        }

        if (result) {
            this._convertedSTLPath = result;
        }
        return result;
    }

    private getOpenSCADFailureDetailsFromLastRun(): string | undefined {
        if (this._lastOpenSCADWorkerLogLines.length === 0) {
            return undefined;
        }

        const interesting = this._lastOpenSCADWorkerLogLines
            .map(line => `${line ?? ''}`.trim())
            .filter(line => line.length > 0)
            .filter(line => {
                const lower = line.toLowerCase();
                return !lower.includes("unknown error") &&  // Don't tell user we don't know what happened 
                       (lower.includes('error')
                        || lower.includes("warning")
                        || lower.includes("can't parse file")
                        || lower.includes('did not generate valid output'));
            });

        const candidateLines = interesting.length > 0
            ? interesting
            : this._lastOpenSCADWorkerLogLines
                .map(line => `${line ?? ''}`.trim())
                .filter(line => line.length > 0)
                .slice(-20);

        if (candidateLines.length === 0) {
            return undefined;
        }

        return candidateLines.join('\n');
    }

    // Check if file is OpenSCAD
    private isOpenSCADFile(filePath: string): boolean {
        return isOpenSCADFile(filePath);
    }

    public get resource(): vscode.Uri {
        return this._resource;
    }

    public async refresh() {
        this._refreshPending = true;

        // Coalesce refresh requests while processing.
        // Avoid repeatedly cancelling in-flight OpenSCAD conversions, which can churn workers
        // and cause the renderer to become unresponsive after several rapid refreshes.
        if (this._processing) {
            this._trace.appendLine("Refresh requested while processing; deferring until current pass completes.");
            return;
        }

        this._refreshPending = false;
        this.loadResource();
    }

    private isOpenSCADCustomizerEnabled(): boolean {
        const config = vscode.workspace.getConfiguration('urdf-editor');
        return config.get<boolean>('OpenSCADCustomizerEnabled', true);
    }

    private updateColors() {
        if (this._webview) {
            const config = vscode.workspace.getConfiguration("urdf-editor");
            // Convert degrees to radians for camera angles
            const alphaInDegrees = config.get("CameraAlpha", 12);
            const betaInDegrees = config.get("CameraBeta", 75);
            const alphaInRadians = (alphaInDegrees * Math.PI) / 180;
            const betaInRadians = (betaInDegrees * Math.PI) / 180;
            
            this._webview.webview.postMessage({ 
                command: 'colors', 
                cameraRadius: config.get("CameraDistanceToRobot", 1),
                defaultCameraAlpha: alphaInRadians,
                defaultCameraBeta: betaInRadians,
                defaultCameraRadius: config.get("CameraDistanceToRobot", 1),
                backgroundColor: config.get("BackgroundColor", "#000000"),
                gridLineColor: config.get("GridMinorColor", "#00FF00"),
                gridMainColor: config.get("GridMainColor", "#001100"),
                gridMinorOpacity: config.get("GridMinorOpacity", "0.4"),
                majorUnitFrequency: config.get("GridFrequency", "5"),
                gridRatio: config.get("GridRatio", "0.1"),
                debugUI: config.get("DebugUI", "false"),
                mirrorReflectivity: config.get("MirrorReflectivity", 0),
            });
        }
    }

    private async loadResource()  {
        this._processing = true;

        if (!this._webview) {
            this._processing = false;
            this._trace.appendLine("Webview is not available, cannot load resource.");
            return;
        }

        try {
            // Check if this is an OpenSCAD file
            if (this.isOpenSCADFile(this._resource.fsPath)) {
                // Handle OpenSCAD file - convert to STL and display as 3D model
                const stlPath = await this.convertOpenSCAD(this._resource.fsPath);
                if (stlPath) {
                    let scadText = '';
                    try {
                        scadText = await fs.promises.readFile(this._resource.fsPath, 'utf8');
                        this._scadCustomizerParseResult = parseOpenSCADCustomizerVariables(scadText);

                        // Keep overrides only for currently customizable (visible) variables.
                        // This ensures variables moved under /* [Hidden] */ are no longer controlled.
                        const allowedVariableNames = new Set(
                            this._scadCustomizerParseResult.variables.map(v => v.name)
                        );
                        const filteredOverrides: Record<string, OpenSCADCustomizerValue> = {};
                        for (const [key, value] of Object.entries(this._scadParameterOverrides)) {
                            if (allowedVariableNames.has(key)) {
                                filteredOverrides[key] = value;
                            }
                        }
                        this._scadParameterOverrides = filteredOverrides;
                    } catch (parseError: any) {
                        this._scadCustomizerParseResult = {
                            variables: [],
                            warnings: [{
                                line: 0,
                                message: `Failed to parse OpenSCAD customizer variables: ${parseError instanceof Error ? parseError.message : String(parseError)}`
                            }]
                        };
                    }

                    const stlUri = vscode.Uri.file(stlPath);
                    
                    this._trace.appendLine("OpenSCAD file previewing: " + this._resource.toString());
                    
                    this._webview.webview.postMessage({ command: 'previewFile', previewFile: this._resource.path});
                    this._webview.webview.postMessage({ command: 'clearErrorOverlay' });

                    const hasCustomizableContent = (this._scadCustomizerParseResult?.variables.length || 0) > 0;
                    const customizerEnabledInSettings = this.isOpenSCADCustomizerEnabled();
                    this._webview.webview.postMessage({
                        command: 'openscadCustomizerModel',
                        enabled: hasCustomizableContent && customizerEnabledInSettings,
                        autoPreview: this._autoPreviewCustomizer,
                        overrides: this._scadParameterOverrides,
                        model: this._scadCustomizerParseResult,
                        scadText
                    });
                    this._webview.webview.postMessage({
                        command: 'view3DFile',
                        filename: this._webview.webview.asWebviewUri(stlUri).toString()
                    });
                } else {
                    if (isOpenSCADEmptyOutput(this._lastOpenSCADWorkerLogLines)) {
                        // An empty top-level model can be intentional (for example, a customizer
                        // selection that disables every part). Clear stale geometry without
                        // presenting this as a render failure.
                        this._convertedSTLPath = undefined;
                        this._webview.webview.postMessage({ command: 'clear3DFile' });
                        this._webview.webview.postMessage({ command: 'clearErrorOverlay' });
                    } else {
                        const failureDetails = this.getOpenSCADFailureDetailsFromLastRun();
                        this._webview.webview.postMessage({
                            command: 'error',
                            text: failureDetails
                                || 'OpenSCAD conversion failed. No renderable output was generated.'
                        });
                    }
                }
            } else {
                this._scadCustomizerParseResult = undefined;
                this._scadParameterOverrides = {};
                this._scadParameterConfiguration = undefined;
                // Handle URDF/Xacro files
                var [urdfText, packagesNotFound] = await util.processXacro(this._resource.fsPath.toString(), 
                    (packageName :vscode.Uri) => {
                        if (!this._webview) {
                            return packageName.fsPath.toString();
                        }
                        // Convert the package name to a webview URI
                        return this._webview.webview.asWebviewUri(packageName).toString();
                    });

                var previewFile = this._resource.toString();

                this._trace.appendLine("URDF previewing: " + previewFile);
                this._trace.append(urdfText);
                this._webview.webview.postMessage({ command: 'previewFile', previewFile: this._resource.path});
                this._webview.webview.postMessage({ command: 'clearErrorOverlay' });
                this._webview.webview.postMessage({ command: 'openscadCustomizerModel', enabled: false });
                this._webview.webview.postMessage({ command: 'urdf', urdf: urdfText });

                if (packagesNotFound.length > 0) {
       
                    // Log each package not found
                    for (const pkg of packagesNotFound) {
                        this._trace.appendLine(`\nPackage not found: ${pkg}`);
                    }
                    
                    this._trace.appendLine("\nNOTE: This version of the URDF Renderer will not look for packages outside the workspace.");
                    // Show missing packages as a temporary status bar message
                    vscode.window.setStatusBarMessage(
                        `$(warning) ${packagesNotFound.length} package(s) not found. Check 'URDF Editor' output for details.`, 
                        10000  // show for 10 seconds
                    );
                }
            }

        } catch (err : any) {
            this._webview?.webview.postMessage({
                command: 'error',
                text: err?.stack || err?.message || String(err)
            });
            vscode.window.showErrorMessage(err.message);
        } finally {
            this._processing = false;

            // If another refresh came in while processing, immediately start a fresh pass.
            if (this._refreshPending) {
                this._refreshPending = false;
                this.loadResource();
            }
        }
    }

    public static async revive(
        webview: vscode.WebviewPanel,
        context: vscode.ExtensionContext,
        trace: vscode.OutputChannel,
        state: any,
    ): Promise<URDFPreview> {
        const resource = vscode.Uri.file(state.previewFile);

        const preview = new URDFPreview(
            webview,
            context,
            resource,
            trace);

        preview._scadParameterOverrides = state.scadParameterOverrides || {};
        preview._scadParameterConfiguration = state.scadParameterConfiguration;
        preview._autoPreviewCustomizer = state.autoPreviewCustomizer ?? true;

        return preview;
    }    

    public matchesResource(
        otherResource: vscode.Uri
    ): boolean {
        return this.isPreviewOf(otherResource);
    }

    public reveal() {
        this._webview?.reveal();
    }    

    private isPreviewOf(resource: vscode.Uri): boolean {
        return this._resource.fsPath === resource.fsPath;
    }

    private readonly _onDisposeEmitter = new vscode.EventEmitter<void>();
    public readonly onDispose = this._onDisposeEmitter.event;    
    
    private readonly _onDidChangeViewStateEmitter = new vscode.EventEmitter<vscode.WebviewPanelOnDidChangeViewStateEvent>();
    public readonly onDidChangeViewState = this._onDidChangeViewStateEmitter.event;

    public update(resource: vscode.Uri) {
        const editor = vscode.window.activeTextEditor;

        // If we have changed resources, cancel any pending updates
        const isResourceChange = resource.fsPath !== this._resource.fsPath;
        this._resource = resource;
        // Schedule update if none is pending
        this.refresh();
    }
    
    public dispose() {
        while (this._disposables.length) {
            const disposable = this._disposables.pop();
            if (disposable) {
                disposable.dispose();
            }
        }

        this._onDisposeEmitter.fire();
        this._onDisposeEmitter.dispose();

        this._onDidChangeViewStateEmitter.dispose();
        this._webview?.dispose();    
        this._webview = undefined;
        this._processing = false;
        this._refreshPending = false;
    }


    /**
   * Defines and returns the HTML that should be rendered within the webview panel.
   *
   * @remarks This is also the place where *references* to CSS and JavaScript files
   * are created and inserted into the webview HTML.
   *
   * @param webview A reference to the extension webview
   * @param extensionUri The URI of the directory containing the extension
   * @returns A template string literal containing the HTML that should be
   * rendered within the webview panel
   */
    private _getWebviewContent(webview: vscode.Webview, extensionUri: vscode.Uri) {
        const webviewUri = util.getUri(webview, extensionUri, ["dist", "webview.js"]);
        const webviewUriSourceMap = util.getUri(webview, extensionUri, ["dist", "webview.js.map"]);
        const webviewUriUrdf = util.getUri(webview, extensionUri, ["node_modules/@polyhobbyist/babylon_ros/dist", "ros.js"]);
        const webviewUriBabylon = util.getUri(webview, extensionUri, ["node_modules/babylonjs", "babylon.max.js"]);
        const nonce = util.getNonce();

        // Tip: Install the es6-string-html VS Code extension to enable code highlighting below
        return /*html*/ `
            <!DOCTYPE html>
            <html lang="en">
            <head>
                <meta charset="UTF-8">
                <meta name="viewport" content="width=device-width, initial-scale=1.0">
                <!--meta http-equiv="Content-Security-Policy" content="default-src 'none'; style-src ${webview.cspSource}; font-src ${webview.cspSource}; img-src ${webview.cspSource} https:; script-src 'nonce-${nonce}';"-->
                <style nonce="${nonce}">
                html,
                body {
                overflow: hidden;
                width: 100%;
                height: 100%;
                margin: 0;
                padding: 0;
                font-family: var(--vscode-font-family, sans-serif);
                }

                #previewLayout {
                width: 100%;
                height: 100%;
                display: flex;
                }

                #renderContainer {
                flex: 1;
                min-width: 0;
                height: 100%;
                position: relative;
                }

                #renderCanvas {
                width: 100%;
                height: 100%;
                touch-action: none;
                }

                #customizerPane {
                width: 320px;
                min-width: 260px;
                max-width: 420px;
                border-left: 1px solid var(--vscode-panel-border, #3c3c3c);
                background: var(--vscode-editor-background, #1e1e1e);
                color: var(--vscode-foreground, #cccccc);
                display: none;
                flex-direction: column;
                }

                #customizerPane.visible {
                display: flex;
                }

                #customizerHeader {
                display: flex;
                align-items: center;
                padding: 10px;
                border-bottom: 1px solid var(--vscode-panel-border, #3c3c3c);
                font-weight: 600;
                }

                #customizerCollapse,
                #customizerExpand {
                width: 26px;
                height: 26px;
                border: 0;
                border-radius: 4px;
                background: transparent;
                color: var(--vscode-foreground, #cccccc);
                font: 16px monospace;
                cursor: pointer;
                }

                #customizerCollapse {
                margin-left: auto;
                }

                #customizerExpand {
                position: absolute;
                top: 10px;
                right: 0;
                z-index: 10;
                height: 34px;
                border: 1px solid var(--vscode-panel-border, #3c3c3c);
                border-right: 0;
                border-radius: 5px 0 0 5px;
                background: var(--vscode-editor-background, #1e1e1e);
                }

                #customizerCollapse:hover,
                #customizerExpand:hover {
                background: var(--vscode-list-hoverBackground, #373737);
                }

                #customizerWarningIndicator {
                margin-left: 6px;
                color: var(--vscode-editorWarning-foreground, #cca700);
                }

                #customizerToolbar {
                padding: 8px 10px;
                display: grid;
                gap: 8px;
                border-bottom: 1px solid var(--vscode-panel-border, #3c3c3c);
                }

                #customizerToolbar label {
                grid-column: 1 / -1;
                }

                .customizer-toolbar-row {
                display: flex;
                gap: 8px;
                }

                .customizer-toolbar-row button {
                flex: 1;
                }

                #customizerVariables {
                padding: 10px;
                overflow-y: auto;
                flex: 1;
                }

                .customizer-tab-title {
                margin-top: 12px;
                margin-bottom: 6px;
                font-size: 12px;
                font-weight: 700;
                text-transform: uppercase;
                opacity: 0.8;
                }

                .customizer-field {
                margin-bottom: 10px;
                }

                .customizer-field label {
                display: block;
                font-size: 12px;
                margin-bottom: 4px;
                }

                .customizer-field input,
                .customizer-field select {
                width: 100%;
                box-sizing: border-box;
                background: var(--vscode-input-background, #3c3c3c);
                color: var(--vscode-input-foreground, #cccccc);
                border: 1px solid var(--vscode-input-border, #3c3c3c);
                padding: 4px 6px;
                }

                                #openscadErrorOverlay {
                                position: absolute;
                                inset: 16px;
                                z-index: 40;
                                display: none;
                                align-items: stretch;
                                justify-content: stretch;
                                pointer-events: none;
                                }

                                #openscadErrorOverlay.visible {
                                display: flex;
                                }

                                #openscadErrorPanel {
                                pointer-events: auto;
                                width: min(880px, 100%);
                                max-height: calc(100% - 8px);
                                margin: auto;
                                display: grid;
                                grid-template-rows: auto auto minmax(120px, 1fr);
                                border-radius: 12px;
                                border: 1px solid var(--vscode-inputValidation-errorBorder,
                                        var(--vscode-editorError-foreground, #f87171));
                                background: linear-gradient(
                                        160deg,
                                        color-mix(in srgb,
                                            var(--vscode-editor-background, #111827) 90%,
                                            #0a0f1c 10%),
                                        color-mix(in srgb,
                                            var(--vscode-editor-background, #111827) 82%,
                                            #120815 18%)
                                );
                                box-shadow:
                                        0 16px 48px rgba(0, 0, 0, 0.5),
                                        0 0 0 1px color-mix(in srgb,
                                            var(--vscode-editorError-foreground, #f87171) 36%,
                                            transparent);
                                backdrop-filter: blur(8px);
                                overflow: hidden;
                                }

                                #openscadErrorHeader {
                                display: flex;
                                align-items: center;
                                justify-content: space-between;
                                gap: 12px;
                                padding: 10px 12px;
                                border-bottom: 1px solid var(--vscode-panel-border, #3c3c3c);
                                background: color-mix(in srgb,
                                    var(--vscode-editor-background, #111827) 75%,
                                    transparent);
                                }

                                .openscad-error-title {
                                display: flex;
                                align-items: center;
                                gap: 8px;
                                font-size: 12px;
                                font-weight: 700;
                                letter-spacing: 0.03em;
                                text-transform: uppercase;
                                color: var(--vscode-editorError-foreground, #f87171);
                                }

                                .openscad-error-pulse {
                                width: 8px;
                                height: 8px;
                                border-radius: 999px;
                                background: var(--vscode-editorError-foreground, #f87171);
                                box-shadow: 0 0 10px var(--vscode-editorError-foreground, #f87171);
                                animation: openscadErrorPulse 1.6s infinite;
                                }

                                @keyframes openscadErrorPulse {
                                0% { opacity: 0.65; transform: scale(0.95); }
                                50% { opacity: 1; transform: scale(1.12); }
                                100% { opacity: 0.65; transform: scale(0.95); }
                                }

                                #openscadErrorClose {
                                background: var(--vscode-button-secondaryBackground,
                                    var(--vscode-button-background, #374151));
                                color: var(--vscode-button-secondaryForeground,
                                    var(--vscode-button-foreground, #f9fafb));
                                border: 1px solid var(--vscode-button-border, transparent);
                                border-radius: 6px;
                                padding: 3px 9px;
                                font-size: 12px;
                                cursor: pointer;
                                }

                                #openscadErrorClose:hover {
                                background: var(--vscode-button-secondaryHoverBackground,
                                    var(--vscode-button-hoverBackground, #4b5563));
                                }

                                #openscadErrorSubtitle {
                                padding: 8px 12px;
                                border-bottom: 1px solid var(--vscode-panel-border, #3c3c3c);
                                color: var(--vscode-descriptionForeground,
                                    var(--vscode-foreground, #d1d5db));
                                font-size: 12px;
                                }

                                #openscadErrorText {
                                margin: 0;
                                padding: 12px;
                                overflow: auto;
                                white-space: pre-wrap;
                                word-break: break-word;
                                font-family: var(--vscode-editor-font-family,
                                    var(--vscode-font-family, monospace));
                                font-size: 12px;
                                line-height: 1.5;
                                color: var(--vscode-editor-foreground, #e5e7eb);
                                background: color-mix(in srgb,
                                    var(--vscode-textCodeBlock-background,
                                        var(--vscode-editor-background, #0b1020)) 92%,
                                    black 8%);
                                }

                /* Map babylon_ros built-in customizer CSS variables to
                   VS Code theme tokens so the panel always matches the
                   user's color scheme. */
                :root {
                --customizer-text:
                    var(--vscode-editor-foreground, #e5e7eb);
                --customizer-label:
                    var(--vscode-editor-foreground, #e5e7eb);
                --customizer-border:
                    var(--vscode-input-border,
                        var(--vscode-panel-border, #4b5563));
                --customizer-input-bg:
                    var(--vscode-input-background, #0f172a);
                --customizer-field-bg:
                    var(--vscode-sideBar-background, transparent);
                --customizer-tab-border:
                    var(--vscode-panel-border,
                        var(--vscode-tab-border, #4b5563));
                --customizer-tab-active:
                    var(--vscode-button-background, #3b82f6);
                }
            </style>
            <title>URDF Preview</title>
            </head>
            <body>
                <div id="previewLayout">
                    <div id="renderContainer">
                        <canvas id="renderCanvas" touch-action="none"></canvas>
                        <button id="customizerExpand" type="button" hidden aria-controls="customizerPane"
                            title="Expand OpenSCAD Customizer" aria-label="Expand OpenSCAD Customizer">&lt;</button>
                        <div id="openscadErrorOverlay" role="alert" aria-live="assertive" aria-label="OpenSCAD Error Overlay">
                            <section id="openscadErrorPanel">
                                <header id="openscadErrorHeader">
                                    <div class="openscad-error-title">
                                        <span class="openscad-error-pulse" aria-hidden="true"></span>
                                        OpenSCAD Render Error
                                    </div>
                                    <button id="openscadErrorClose" type="button" title="Dismiss error overlay">Dismiss</button>
                                </header>
                                <pre id="openscadErrorText"></pre>
                            </section>
                        </div>
                    </div>
                    <aside id="customizerPane" aria-label="OpenSCAD Customizer">
                        <div id="customizerHeader">
                            OpenSCAD Customizer
                            <span id="customizerWarningIndicator" hidden tabindex="0" role="img"
                                title="Customizer warnings: see URDF Editor in the Output panel."
                                aria-label="Customizer warnings: see URDF Editor in the Output panel.">&#9888;</span>
                            <button id="customizerCollapse" type="button" aria-controls="customizerPane"
                                title="Collapse OpenSCAD Customizer" aria-label="Collapse OpenSCAD Customizer">&gt;</button>
                        </div>
                        <div id="customizerToolbar">
                            <label style="display:flex;align-items:center;gap:6px;font-size:12px;">
                                <input id="customizerAutoPreview" type="checkbox" checked />
                                Auto Preview
                            </label>
                            <div class="customizer-toolbar-row">
                                <button id="customizerApply" type="button">Apply</button>
                                <button id="customizerReset" type="button">Reset</button>
                            </div>
                            <div class="customizer-toolbar-row">
                                <button id="customizerSave" type="button" title="Save the current configuration as an OpenSCAD JSON profile">Save</button>
                                <button id="customizerLoad" type="button" title="Load an OpenSCAD JSON profile">Load</button>
                                <button id="customizerExport" type="button" title="Export all parts with the current configuration">Export</button>
                            </div>
                            <input id="customizerProfileFile" type="file" accept=".json,application/json" hidden />
                        </div>
                        <div id="customizerVariables"></div>
                    </aside>
                </div>
                <script type="module" nonce="${nonce}" src="${webviewUriBabylon}"></script>
                <script type="module" nonce="${nonce}" src="${webviewUri}"></script>
            </body>
            </html>
        `;
    }

    private _setWebviewMessageListener(webview: vscode.Webview) {
        webview.onDidReceiveMessage(
        (message: any) => {
            const command = message.command;
            const text = message.text;
    
            switch (command) {
            case "info":
                vscode.window.showInformationMessage(text);
                return;
            case "error":
                vscode.window.showErrorMessage(text);
                return;
            case "trace":
                this._trace.appendLine(text);
                return;
            case "ready":
                this.refresh();
                return;

            case "openscadCustomizerSetValues":
                if (message.values && typeof message.values === 'object') {
                    // Replace current overrides with the active customizer values.
                    // Avoid merging to prevent stale/hidden variable keys from lingering.
                    this._scadParameterOverrides = message.values;
                }

                if (typeof message.autoPreview === 'boolean') {
                    this._autoPreviewCustomizer = message.autoPreview;
                }

                if (message.applyNow) {
                    this.refresh();
                }
                return;

            case "openscadCustomizerApply":
                this.refresh();
                return;

            case "openscadCustomizerExport":
                return vscode.commands.executeCommand('urdf-editor.exportScadPartsWithProfile', this._resource, {
                    jsonContent: message.jsonContent,
                    parameterSetName: message.parameterSetName
                });

            case "openscadCustomizerReset":
                this._scadParameterOverrides = {};
                this._scadParameterConfiguration = undefined;
                this._webview?.webview.postMessage({
                    command: 'openscadCustomizerResetValues'
                });
                this.refresh();
                return;

            case "openscadCustomizerSetParameterConfig":
                if (typeof message.jsonContent === 'string' && typeof message.parameterSetName === 'string') {
                    this._scadParameterConfiguration = {
                        jsonContent: message.jsonContent,
                        parameterSetName: message.parameterSetName
                    };
                } else {
                    this._scadParameterConfiguration = undefined;
                }

                if (message.applyNow) {
                    this.refresh();
                }
                return;

            case "openscadCustomizerClearParameterConfig":
                this._scadParameterConfiguration = undefined;
                if (message.applyNow) {
                    this.refresh();
                }
                return;

            case "openscadCustomizerSetAutoPreview":
                if (typeof message.value === 'boolean') {
                    this._autoPreviewCustomizer = message.value;
                }
                return;

            case "screenshotResult":
                // Find and resolve matching screenshot requests
                this._pendingScreenshots = this._pendingScreenshots.filter(pending => {
                    if (pending.width === message.width && pending.height === message.height) {
                        if (message.success) {
                            pending.resolve(message.base64Image);
                        } else {
                            pending.reject(message.text || 'Screenshot failed');
                        }
                        return false; // Remove from array
                    }
                    return true; // Keep in array
                });
            }
        },
        undefined,
        this._disposables
        );
    }
    }
