/**
 * OpenSCAD integration surface for rde-urdf.
 *
 * Provides a typed wrapper around babylon_ros OpenSCAD utilities
 * for file-based conversion in VS Code extensions.
 */

import * as impl from '@ranchhandrobotics/babylon_ros/openscad';
import { parseOpenSCADCustomizer } from '@ranchhandrobotics/babylon_ros';
import { existsSync, promises as fs } from 'fs';
import * as path from 'path';
import * as vscode from 'vscode';
import { compileOpenSCAD } from './openscadCompiler';

export type OpenSCADCustomizerValue = string | number | boolean | number[];

export interface OpenSCADCustomizerRangeConstraint {
  min?: number;
  max?: number;
  step?: number;
}

export interface OpenSCADCustomizerOption {
  value: string | number;
  label?: string;
}

export type OpenSCADCustomizerWidgetType =
  | 'slider'
  | 'spinbox'
  | 'checkbox'
  | 'dropdown'
  | 'vector'
  | 'textbox';

export interface OpenSCADCustomizerParseWarning {
  line: number;
  message: string;
}

export interface OpenSCADCustomizerVariable {
  name: string;
  valueType: 'string' | 'number' | 'boolean' | 'vector';
  defaultValue: OpenSCADCustomizerValue;
  tab?: string;
  hidden?: boolean;
  description?: string;
  widget?: OpenSCADCustomizerWidgetType;
  options?: OpenSCADCustomizerOption[];
  range?: OpenSCADCustomizerRangeConstraint;
  maxLength?: number;
  rawConstraint?: string;
  line?: number;
}

export interface OpenSCADCustomizerParseResult {
  variables: OpenSCADCustomizerVariable[];
  warnings: OpenSCADCustomizerParseWarning[];
  firstBraceLine?: number;
}

export interface OpenSCADParameterConfiguration {
  jsonContent: string;
  parameterSetName: string;
}

export interface OpenSCADValidationResult {
  valid: boolean;
  errors: string[];
  warnings: string[];
}

export interface OpenSCADLibraryModule {
  name: string;
  signature?: string;
  comment?: string;
  parameters?: string[];
}

export interface OpenSCADLibraryFile {
  filePath?: string;
  relativePath: string;
  headerComment?: string;
  modules: OpenSCADLibraryModule[];
}

export interface OpenSCADLibrariesDocumentation {
  generatedAt: string;
  libraryPaths: string[];
  libraries: OpenSCADLibraryFile[];
}

export const isOpenSCADFile = impl.isOpenSCADFile as (filePath: string) => boolean;
export const getDefaultOpenSCADLibraryPaths = impl.getDefaultOpenSCADLibraryPaths as () => string[];
export const getAllOpenSCADLibraryPaths = impl.getAllOpenSCADLibraryPaths as (
  workspaceRoot?: string,
  scadFilePathOrConfiguredPaths?: string[] | string,
) => Promise<string[]>;
export const convertOpenSCADCancellable = impl.convertOpenSCADCancellable as (
  scadFilePath: string,
  trace: any,
  token?: any,
  options?: {
    timeout?: number;
    parameterOverrides?: Record<string, OpenSCADCustomizerValue>;
    parameterConfiguration?: OpenSCADParameterConfiguration;
    outputFormat?: 'stl' | 'svg' | 'glb';
    workspaceRoot?: string;
    configuredLibraryPaths?: string[];
  },
) => Promise<string | null>;
export const convertOpenSCADWithNodeWorker = impl.convertOpenSCADWithNodeWorker as (
  scadFilePath: string,
  trace?: any,
  options?: {
    timeout?: number;
    outputFormat?: 'stl' | 'svg' | 'glb';
    workspaceRoot?: string;
    configuredLibraryPaths?: string[];
    parameterOverrides?: Record<string, OpenSCADCustomizerValue>;
    parameterConfiguration?: OpenSCADParameterConfiguration;
  },
) => Promise<string | null>;
export const exportOpenSCAD = impl.exportOpenSCAD as (
  scadFilePath: string,
  exportFormat: 'stl' | 'svg',
  trace: any,
  token?: any,
  options?: {
    timeout?: number;
    parameterOverrides?: Record<string, OpenSCADCustomizerValue>;
    suppressErrorMessage?: boolean;
    workspaceRoot?: string;
    configuredLibraryPaths?: string[];
  },
) => Promise<string | null>;
export const generateOpenSCADLibrariesDocumentation = impl.generateOpenSCADLibrariesDocumentation as (
  workspaceRoot?: string,
) => Promise<OpenSCADLibrariesDocumentation>;
export const convertLibrariesDocumentationToMarkdown = impl.convertLibrariesDocumentationToMarkdown as (
  doc: OpenSCADLibrariesDocumentation,
) => string;
export const generateAndSaveLibrariesDocumentation = impl.generateAndSaveLibrariesDocumentation as (
  outputPath: string,
  workspaceRoot?: string,
) => Promise<void>;
export function getOpenSCADLibraryOptions(scadFilePath: string) {
  const uri = vscode.Uri.file(scadFilePath);
  const folders = vscode.workspace.workspaceFolders ?? [];
  const workspaceRoot = vscode.workspace.getWorkspaceFolder(uri)?.uri.fsPath
    ?? folders[0]?.uri.fsPath
    ?? path.dirname(scadFilePath);
  const config = vscode.workspace.getConfiguration('urdf-editor', uri);
  const configuredLibraryPaths = Array.from(new Set([
    ...config.get<string[]>('OpenSCADLibraryPaths', []),
    ...folders.map(folder => folder.uri.fsPath),
  ]));
  return { workspaceRoot, configuredLibraryPaths };
}

export async function validateOpenSCAD(
  scadFilePath: string,
  scadContent?: string,
): Promise<OpenSCADValidationResult> {
  const bundledRuntime = path.join(__dirname, 'openscad-wasm');
  const wasmDirectory = existsSync(bundledRuntime)
    ? bundledRuntime
    : path.resolve(__dirname, '..', '..', 'dist', 'openscad-wasm');
  const content = scadContent ?? await fs.readFile(scadFilePath, 'utf8');
  const { workspaceRoot, configuredLibraryPaths } = getOpenSCADLibraryOptions(scadFilePath);
  const libraryPaths = await getAllOpenSCADLibraryPaths(workspaceRoot, configuredLibraryPaths);
  return compileOpenSCAD(wasmDirectory, content, scadFilePath, libraryPaths);
}
export const parseOpenSCADCustomizerVariables: (
  scadText: string,
) => OpenSCADCustomizerParseResult = parseOpenSCADCustomizer;
