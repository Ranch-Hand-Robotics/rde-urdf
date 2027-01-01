import * as vscode from 'vscode';
import * as path from 'path';
import * as fs from 'fs';
import type { OpenSCADParameterConfiguration } from './openscad';
import {
    isOpenSCADPartPattern,
    iterateOpenSCADPartPattern,
} from './openscadPartPattern';
import { resolveOpenSCADPartsOutputDirectory } from './openscadOutputDirectory';

export interface OpenSCADParameterProfile {
    fileFormatVersion: string;
    parameterSets: Record<string, Record<string, unknown>>;
}

interface OpenSCADPartsExportProfile {
    parameterConfiguration?: OpenSCADParameterConfiguration;
    filenamePrefix: string;
}

export function parseOpenSCADParameterProfile(jsonContent: string): OpenSCADParameterProfile {
    let parsed: unknown;
    try {
        parsed = JSON.parse(jsonContent);
    } catch (error) {
        throw new Error(`Invalid JSON: ${error instanceof Error ? error.message : String(error)}`);
    }

    if (!parsed || typeof parsed !== 'object' || Array.isArray(parsed)) {
        throw new Error('The profile must be a JSON object.');
    }

    const candidate = parsed as Record<string, unknown>;
    if (candidate.fileFormatVersion !== '1') {
        throw new Error('Unsupported or missing OpenSCAD profile fileFormatVersion.');
    }
    if (!candidate.parameterSets || typeof candidate.parameterSets !== 'object' || Array.isArray(candidate.parameterSets)) {
        throw new Error('The profile must contain a parameterSets object.');
    }

    const parameterSets = candidate.parameterSets as Record<string, unknown>;
    for (const [setName, values] of Object.entries(parameterSets)) {
        if (!values || typeof values !== 'object' || Array.isArray(values)) {
            throw new Error(`Parameter set '${setName}' must be an object.`);
        }
    }

    if (Object.keys(parameterSets).length === 0) {
        throw new Error('The profile does not contain any parameter sets.');
    }

    return {
        fileFormatVersion: '1',
        parameterSets: parameterSets as Record<string, Record<string, unknown>>,
    };
}

export function setOpenSCADProfileParameter(
    configuration: OpenSCADParameterConfiguration,
    name: string,
    value: unknown,
): OpenSCADParameterConfiguration {
    const profile = parseOpenSCADParameterProfile(configuration.jsonContent);
    const selectedSet = profile.parameterSets[configuration.parameterSetName];
    if (!selectedSet) {
        throw new Error(`Parameter set '${configuration.parameterSetName}' was not found in the profile.`);
    }

    profile.parameterSets[configuration.parameterSetName] = {
        ...selectedSet,
        [name]: value,
    };

    return {
        jsonContent: JSON.stringify(profile),
        parameterSetName: configuration.parameterSetName,
    };
}

async function moveExportedFile(sourcePath: string, destinationPath: string): Promise<void> {
    await fs.promises.rm(destinationPath, { force: true });
    try {
        await fs.promises.rename(sourcePath, destinationPath);
    } catch (error) {
        const code = error && typeof error === 'object' && 'code' in error
            ? String((error as NodeJS.ErrnoException).code)
            : '';
        if (code !== 'EXDEV') {
            throw error;
        }
        await fs.promises.copyFile(sourcePath, destinationPath);
        await fs.promises.rm(sourcePath, { force: true });
    }
}

function getDocumentUriFromCommandArg(uri?: vscode.Uri): vscode.Uri | undefined {
    if (uri) {
        return uri;
    }
    return vscode.window.activeTextEditor?.document.uri;
}

function extractOpenSCADParts(scadText: string): string[] {
    const normalizeValue = (raw: string): string => raw
        .replace(/\\"/g, '"')
        .replace(/\\'/g, "'")
        .replace(/\\n/g, '\n')
        .replace(/\\t/g, '\t')
        .trim();

    const extractQuotedStrings = (source: string): string[] => {
        const stringRegex = /"((?:\\.|[^"\\])*)"|'((?:\\.|[^'\\])*)'/g;
        const values: string[] = [];
        let match: RegExpExecArray | null;

        while ((match = stringRegex.exec(source)) !== null) {
            const raw = match[1] ?? match[2] ?? '';
            const normalized = normalizeValue(raw);
            if (normalized.length > 0) {
                values.push(normalized);
            }
        }

        return values;
    };

    const arrayAssignmentMatch = scadText.match(/(^|\n)\s*(?:part|parts)\s*=\s*\[([\s\S]*?)\]\s*;/i);
    if (arrayAssignmentMatch) {
        return extractQuotedStrings(arrayAssignmentMatch[2]);
    }

    const dropdownConstraintMatch = scadText.match(/(^|\n)\s*part\s*=\s*(?:"(?:\\.|[^"\\])*"|'(?:\\.|[^'\\])*'|[^;]+?)\s*;\s*\/\/\s*\[([^\]]+)\]/i);
    if (!dropdownConstraintMatch) {
        return [];
    }

    return dropdownConstraintMatch[2]
        .split(',')
        .map(value => normalizeValue(value))
        .filter(value => value.length > 0);
}

function isLikely2DPart(partName: string): boolean {
    const name = partName.toLowerCase().replace(/[_-]+/g, ' ');

    if (/(\b3d\b|\bstl\b|solid|volume)/i.test(name)) {
        return false;
    }

    return /(\b2d\b|\bsvg\b|laser\s*cut|lasercut|flat|outline|profile|sheet|panel|plate)/i.test(name);
}

export function getPreferredExportFormats(partName: string): Array<'stl' | 'svg'> {
    return isLikely2DPart(partName) ? ['svg', 'stl'] : ['stl', 'svg'];
}

function sanitizePartNameForFilename(partName: string): string {
    const sanitized = partName
        .replace(/[<>:"/\\|?*\x00-\x1F]/g, '_')
        .replace(/\s+/g, '_')
        .replace(/_+/g, '_')
        .replace(/^_+|_+$/g, '');

    return sanitized.length > 0 ? sanitized : 'part';
}

async function exportOpenSCADParts(
    documentUri: vscode.Uri,
    tracing: vscode.OutputChannel,
    profiles?: OpenSCADPartsExportProfile[],
): Promise<void> {
    const scadText = await fs.promises.readFile(documentUri.fsPath, 'utf8');
    const parts = extractOpenSCADParts(scadText);

    if (parts.length === 0) {
        vscode.window.showErrorMessage('No part list found. Add something like: part = "assembly"; // [assembly, t_edge, mid]');
        return;
    }

    const { convertOpenSCADWithNodeWorker, exportOpenSCAD } = await import('./openscad');
    const workspaceFolder = vscode.workspace.getWorkspaceFolder(documentUri);
    const workspaceRoot = workspaceFolder?.uri.fsPath;
    const config = vscode.workspace.getConfiguration('urdf-editor', documentUri);
    const outputDirectory = resolveOpenSCADPartsOutputDirectory(
        path.dirname(documentUri.fsPath),
        workspaceRoot,
        config.get<string>('OpenSCADPartsOutputDirectory', ''),
    );
    await fs.promises.mkdir(outputDirectory, { recursive: true });
    const configuredLibraryPaths = [
        ...config.get<string[]>('OpenSCADLibraryPaths', []),
        ...(vscode.workspace.workspaceFolders ?? []).map(f => f.uri.fsPath),
    ];

    await vscode.window.withProgress(
        {
            location: vscode.ProgressLocation.Notification,
            title: profiles ? 'Exporting OpenSCAD parts with profile' : 'Exporting OpenSCAD parts',
            cancellable: true,
        },
        async (progress, token) => {
            const exportedPaths: string[] = [];
            const failedParts: string[] = [];

            const exportPart = async (
                part: string,
                progressMessage: string,
                { parameterConfiguration, filenamePrefix }: OpenSCADPartsExportProfile,
            ): Promise<boolean> => {
                const preferredFormats = getPreferredExportFormats(part);

                progress.report({
                    message: progressMessage,
                });

                let outputPath: string | null = null;
                let outputFormat: 'stl' | 'svg' | null = null;
                const partParameterConfiguration = parameterConfiguration
                    ? setOpenSCADProfileParameter(parameterConfiguration, 'part', part)
                    : undefined;

                for (const format of preferredFormats) {
                    if (token.isCancellationRequested) {
                        return false;
                    }

                    outputPath = parameterConfiguration
                        ? await convertOpenSCADWithNodeWorker(documentUri.fsPath, tracing, {
                            outputFormat: format,
                            parameterConfiguration: partParameterConfiguration,
                            workspaceRoot,
                            configuredLibraryPaths,
                        })
                        : await exportOpenSCAD(documentUri.fsPath, format, tracing, token, {
                            parameterOverrides: { part },
                            suppressErrorMessage: preferredFormats.length > 1,
                            workspaceRoot,
                            configuredLibraryPaths,
                        });

                    if (token.isCancellationRequested) {
                        return false;
                    }

                    if (outputPath) {
                        outputFormat = format;
                        if (format !== preferredFormats[0]) {
                            tracing.appendLine(
                                `Part '${part}' exported as ${format.toUpperCase()} after fallback from ${preferredFormats[0].toUpperCase()}.`
                            );
                        }
                        break;
                    }
                }

                if (!outputPath || !outputFormat) {
                    return false;
                }

                const baseName = path.basename(documentUri.fsPath, '.scad');
                const partName = sanitizePartNameForFilename(part);
                const desiredPath = path.join(outputDirectory, `${filenamePrefix}${baseName}.${partName}.${outputFormat}`);

                try {
                    await moveExportedFile(outputPath, desiredPath);
                    exportedPaths.push(desiredPath);
                } catch (renameError) {
                    const message = renameError instanceof Error ? renameError.message : String(renameError);
                    tracing.appendLine(`Failed to move exported part file '${outputPath}' -> '${desiredPath}': ${message}`);
                    throw new Error(`Failed to move exported part '${part}' into '${outputDirectory}': ${message}`);
                }
                return true;
            };

            for (const profile of profiles ?? [{ parameterConfiguration: undefined, filenamePrefix: '' }]) {
                const profileLabel = profile.parameterConfiguration
                    ? `${profile.parameterConfiguration.parameterSetName}: `
                    : '';
                for (let i = 0; i < parts.length; i++) {
                    if (token.isCancellationRequested) {
                        return;
                    }
                    const part = parts[i];
                    if (isOpenSCADPartPattern(part)) {
                        tracing.appendLine(`Expanding patterned OpenSCAD part '${profileLabel}${part}' (N first, then M).`);
                        const generatedParts = await iterateOpenSCADPartPattern(
                            part,
                            async (expandedPart, m, n) => {
                                if (token.isCancellationRequested) {
                                    return false;
                                }
                                return exportPart(
                                    expandedPart,
                                    `Probing ${profileLabel}${part}: M=${m}, N=${n} (${expandedPart})`,
                                    profile,
                                );
                            },
                        );
                        tracing.appendLine(
                            `Pattern '${profileLabel}${part}' generated ${generatedParts.length} part file(s): ${generatedParts.join(', ') || '(none)'}.`
                        );
                        if (token.isCancellationRequested) {
                            return;
                        }
                        continue;
                    }

                    const generated = await exportPart(
                        part,
                        `Exporting part ${i + 1}/${parts.length}: ${profileLabel}${part}`,
                        profile,
                    );
                    if (token.isCancellationRequested) {
                        return;
                    }
                    if (!generated) {
                        failedParts.push(`${profileLabel}${part}`);
                    }
                }
            }

            if (exportedPaths.length > 0) {
                const summary = failedParts.length > 0
                    ? `Exported ${exportedPaths.length} part file(s). Failed: ${failedParts.join(', ')}`
                    : `Exported ${exportedPaths.length} part file(s) successfully.`;
                vscode.window.showInformationMessage(summary);
            }
        }
    );
}

/**
 * Register OpenSCAD export commands (STL, SVG, and Parts)
 */
export function registerOpenSCADExportCommands(context: vscode.ExtensionContext, tracing: vscode.OutputChannel): void {
    const exportOpenSCADStlCommand = vscode.commands.registerCommand('urdf-editor.exportScadStl', async (uri?: vscode.Uri) => {
        const documentUri = getDocumentUriFromCommandArg(uri);
        if (!documentUri) {
            return;
        }

        if (path.extname(documentUri.fsPath).toLowerCase() !== '.scad') {
            vscode.window.showErrorMessage('This command is only available for .scad (OpenSCAD) files');
            return;
        }

        try {
            const { exportOpenSCAD } = await import('./openscad');
            const workspaceFolder = vscode.workspace.getWorkspaceFolder(documentUri);
            const workspaceRoot = workspaceFolder?.uri.fsPath;
            const config = vscode.workspace.getConfiguration('urdf-editor', documentUri);
            const configuredLibraryPaths = [
                ...config.get<string[]>('OpenSCADLibraryPaths', []),
                ...(vscode.workspace.workspaceFolders ?? []).map(f => f.uri.fsPath),
            ];

            await vscode.window.withProgress(
                {
                    location: vscode.ProgressLocation.Notification,
                    title: 'Exporting OpenSCAD to STL',
                    cancellable: true,
                },
                async (progress, token) => {
                    progress.report({ message: 'Converting .scad to .stl...' });

                    const stlPath = await exportOpenSCAD(documentUri.fsPath, 'stl', tracing, token, {
                        workspaceRoot,
                        configuredLibraryPaths,
                    });

                    if (stlPath) {
                        vscode.window.showInformationMessage(`STL exported successfully: ${stlPath}`);
                    } else if (!token.isCancellationRequested) {
                        vscode.window.showErrorMessage('Failed to export STL. Check the output panel for details.');
                    }
                }
            );
        } catch (error) {
            vscode.window.showErrorMessage(`Failed to export STL: ${error instanceof Error ? error.message : String(error)}`);
            tracing.appendLine(`STL export error: ${error instanceof Error ? error.stack : String(error)}`);
        }
    });

    context.subscriptions.push(exportOpenSCADStlCommand);

    const exportOpenSCADSvgCommand = vscode.commands.registerCommand('urdf-editor.exportSVG', async (uri?: vscode.Uri) => {
        const documentUri = getDocumentUriFromCommandArg(uri);
        if (!documentUri) {
            return;
        }

        if (path.extname(documentUri.fsPath).toLowerCase() !== '.scad') {
            vscode.window.showErrorMessage('SVG export is only available for .scad (OpenSCAD) files');
            return;
        }

        try {
            const { exportOpenSCAD } = await import('./openscad');
            const workspaceFolder = vscode.workspace.getWorkspaceFolder(documentUri);
            const workspaceRoot = workspaceFolder?.uri.fsPath;
            const config = vscode.workspace.getConfiguration('urdf-editor', documentUri);
            const configuredLibraryPaths = [
                ...config.get<string[]>('OpenSCADLibraryPaths', []),
                ...(vscode.workspace.workspaceFolders ?? []).map(f => f.uri.fsPath),
            ];

            await vscode.window.withProgress(
                {
                    location: vscode.ProgressLocation.Notification,
                    title: 'Exporting OpenSCAD to SVG',
                    cancellable: true,
                },
                async (progress, token) => {
                    progress.report({ message: 'Converting .scad to .svg...' });

                    const svgPath = await exportOpenSCAD(documentUri.fsPath, 'svg', tracing, token, {
                        workspaceRoot,
                        configuredLibraryPaths,
                    });

                    if (svgPath) {
                        vscode.window.showInformationMessage(`SVG exported successfully: ${svgPath}`);

                        const openFile = await vscode.window.showInformationMessage(
                            'Would you like to open the exported SVG file?',
                            'Open',
                            'Cancel'
                        );

                        if (openFile === 'Open') {
                            const svgUri = vscode.Uri.file(svgPath);
                            await vscode.commands.executeCommand('vscode.open', svgUri);
                        }
                    } else if (!token.isCancellationRequested) {
                        vscode.window.showErrorMessage('Failed to export SVG. Check the output panel for details.');
                    }
                }
            );
        } catch (error) {
            vscode.window.showErrorMessage(`Failed to export SVG: ${error instanceof Error ? error.message : String(error)}`);
            tracing.appendLine(`SVG export error: ${error instanceof Error ? error.stack : String(error)}`);
        }
    });

    context.subscriptions.push(exportOpenSCADSvgCommand);

    const exportOpenSCADPartsCommand = vscode.commands.registerCommand('urdf-editor.exportScadParts', async (uri?: vscode.Uri) => {
        const documentUri = getDocumentUriFromCommandArg(uri);
        if (!documentUri) {
            return;
        }

        if (path.extname(documentUri.fsPath).toLowerCase() !== '.scad') {
            vscode.window.showErrorMessage('This command is only available for .scad (OpenSCAD) files');
            return;
        }

        try {
            await exportOpenSCADParts(documentUri, tracing);
        } catch (error) {
            vscode.window.showErrorMessage(`Failed to export parts: ${error instanceof Error ? error.message : String(error)}`);
            tracing.appendLine(`Parts export error: ${error instanceof Error ? error.stack : String(error)}`);
        }
    });

    context.subscriptions.push(exportOpenSCADPartsCommand);

    const exportOpenSCADPartsWithProfileCommand = vscode.commands.registerCommand(
        'urdf-editor.exportScadPartsWithProfile',
        async (uri?: vscode.Uri, configurationOrSelection?: OpenSCADParameterConfiguration | vscode.Uri[]) => {
            const documentUri = getDocumentUriFromCommandArg(uri);
            if (!documentUri) {
                return;
            }

            if (path.extname(documentUri.fsPath).toLowerCase() !== '.scad') {
                vscode.window.showErrorMessage('This command is only available for .scad (OpenSCAD) files');
                return;
            }

            try {
                const parameterConfiguration = Array.isArray(configurationOrSelection)
                    ? undefined
                    : configurationOrSelection;
                const selectedUris = parameterConfiguration ? undefined : await vscode.window.showOpenDialog({
                    title: 'Select OpenSCAD Configuration Profile',
                    defaultUri: vscode.Uri.file(path.dirname(documentUri.fsPath)),
                    canSelectFiles: true,
                    canSelectFolders: false,
                    canSelectMany: false,
                    filters: { 'OpenSCAD Configuration Profiles': ['json'] },
                });
                const profileUri = selectedUris?.[0];
                if (!parameterConfiguration && !profileUri) {
                    return;
                }

                const jsonContent = profileUri
                    ? await fs.promises.readFile(profileUri.fsPath, 'utf8')
                    : parameterConfiguration?.jsonContent ?? '';
                const profile = parseOpenSCADParameterProfile(jsonContent);
                if (parameterConfiguration && !Object.prototype.hasOwnProperty.call(profile.parameterSets, parameterConfiguration.parameterSetName)) {
                    throw new Error(`Parameter set '${parameterConfiguration.parameterSetName}' was not found in the profile.`);
                }
                const usedPrefixes = new Set<string>();
                const profiles = Object.keys(profile.parameterSets).map(parameterSetName => {
                    let prefix = parameterSetName
                        .replace(/[<>:"/\\|?*\x00-\x1F]/g, '_')
                        .replace(/_+/g, '_')
                        .replace(/^[_. ]+|[_. ]+$/g, '') || 'profile';
                    if (/^(con|prn|aux|nul|com[1-9]|lpt[1-9])(?:\.|$)/i.test(prefix)) {
                        prefix = `_${prefix}`;
                    }
                    const basePrefix = prefix;
                    let suffix = 2;
                    while (usedPrefixes.has(prefix.toLowerCase())) {
                        prefix = `${basePrefix}_${suffix++}`;
                    }
                    usedPrefixes.add(prefix.toLowerCase());
                    return {
                        parameterConfiguration: { jsonContent, parameterSetName },
                        filenamePrefix: `${prefix}.`,
                    };
                });
                const selectedProfiles = parameterConfiguration
                    ? profiles.filter(profile =>
                        profile.parameterConfiguration.parameterSetName === parameterConfiguration.parameterSetName)
                    : profiles.length === 1
                    ? profiles
                    : (await vscode.window.showQuickPick([
                        { label: 'All', description: 'Export parts for all parameter sets', profiles },
                        ...profiles.map(profile => ({
                            label: profile.parameterConfiguration.parameterSetName,
                            profiles: [profile],
                        })),
                    ], {
                        title: 'Select OpenSCAD Parameter Set',
                        placeHolder: 'Choose a configuration or export parts for all profiles',
                    }))?.profiles;

                if (!selectedProfiles) {
                    return;
                }

                await exportOpenSCADParts(documentUri, tracing, selectedProfiles);
            } catch (error) {
                vscode.window.showErrorMessage(
                    `Failed to export parts with profile: ${error instanceof Error ? error.message : String(error)}`
                );
                tracing.appendLine(
                    `Parts profile export error: ${error instanceof Error ? error.stack : String(error)}`
                );
            }
        }
    );

    context.subscriptions.push(exportOpenSCADPartsWithProfileCommand);
}
