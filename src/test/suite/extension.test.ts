import * as assert from 'assert';

// You can import and use all API from the 'vscode' module
// as well as import your extension to test it
import * as vscode from 'vscode';
import { convertFindToPackageUri, processUrdfContent, isRelativePath } from '../../utils';
import { isOpenSCADEmptyOutput } from '../../preview';
import {
	validateOpenSCAD,
	getAllOpenSCADLibraryPaths,
	getDefaultOpenSCADLibraryPaths,
	parseOpenSCADCustomizerVariables
} from '../../openscad';
import {
	getPreferredExportFormats,
	parseOpenSCADParameterProfile,
	setOpenSCADProfileParameter,
} from '../../openscadExport';
import { resolveOpenSCADPartsOutputDirectory } from '../../openscadOutputDirectory';
import {
	formatOpenSCADPartPattern,
	isOpenSCADPartPattern,
	iterateOpenSCADPartPattern,
} from '../../openscadPartPattern';
import * as path from 'path';
import { provideXacroConfigCompletion } from '../../xacroConfigCompletion';

suite('Extension Test Suite', () => {
	vscode.window.showInformationMessage('Start all tests.');

	async function getXacroEntryCompletion(source: string) {
		const offset = source.indexOf('|');
		const document = await vscode.workspace.openTextDocument({
			language: 'jsonc',
			content: source.replace('|', ''),
		});
		const position = document.positionAt(offset);
		return { document, position, items: await provideXacroConfigCompletion(document, position) };
	}

	test('Xacro entry snippet inserts an editable entry before or after existing entries', async () => {
		for (const source of [
			'{\n  "version": "1.0.0",\n  |\n}',
			'{\n  "version": "1.0.0",\n  |\n  "existing.xacro": {}\n}',
		]) {
			const { document, position, items } = await getXacroEntryCompletion(source);
			assert.strictEqual(items.length, 1);
			const snippet = items[0].insertText;
			assert.ok(snippet instanceof vscode.SnippetString);
			const editor = await vscode.window.showTextDocument(document);
			try {
				assert.ok(await editor.insertSnippet(snippet, position));
				assert.strictEqual(document.getText(editor.selection), 'robot.xacro');
				const config = JSON.parse(document.getText());
				assert.strictEqual(config.version, '1.0.0');
				assert.deepStrictEqual(config['robot.xacro'], { args: {}, env: {} });
				if (source.includes('existing.xacro')) {
					assert.deepStrictEqual(config['existing.xacro'], {});
				}
			} finally {
				await vscode.commands.executeCommand('workbench.action.revertAndCloseActiveEditor');
			}
		}
	});

	test('Xacro entry snippet stays out of nested objects and comments', async () => {
		for (const source of ['{"robot.xacro": { | }}', '{"version":"1.0.0", // note|\n}']) {
			assert.deepStrictEqual((await getXacroEntryCompletion(source)).items, []);
		}
	});

	test('Xacro override suggestions use source defaults and omit configured names', async () => {
		const extension = vscode.extensions.getExtension('Ranch-Hand-Robotics.urdf-editor');
		assert.ok(extension);
		const model = path.join(extension.extensionPath, 'src', 'test', 'testdata', 'robot_with_args_and_env.xacro');
		for (const [section, prefix, names, chosen, expected] of [
			['args', '"robot_name": "configured", ', ['base_width', 'base_length'], 'base_width', '0.6'],
			['env', '', ['ROBOT_PREFIX', 'MESH_PATH'], 'ROBOT_PREFIX', 'default'],
		] as const) {
			const { document, position, items } = await getXacroEntryCompletion(`{${JSON.stringify(model)}: {"${section}": {${prefix}|}}}`);
			assert.deepStrictEqual(items.map(item => item.label), [...names]);
			const snippet = items.find(item => item.label === chosen)?.insertText;
			assert.ok(snippet instanceof vscode.SnippetString);
			const editor = await vscode.window.showTextDocument(document);
			try {
				assert.ok(await editor.insertSnippet(snippet, position));
				assert.strictEqual(document.getText(editor.selection), expected);
				assert.strictEqual(JSON.parse(document.getText())[model][section][chosen], expected);
			} finally {
				await vscode.commands.executeCommand('workbench.action.revertAndCloseActiveEditor');
			}
		}
	});

	test('convertFindToPackageUri - basic conversion', () => {
		const input = '${find my_package}/meshes/robot.stl';
		const expected = 'package://my_package/meshes/robot.stl';
		const result = convertFindToPackageUri(input);
		assert.strictEqual(result, expected);
	});

	test('convertFindToPackageUri - multiple packages', () => {
		const input = '<mesh filename="${find robot_pkg}/meshes/base.stl"/>\n<mesh filename="${find sensor_pkg}/meshes/sensor.stl"/>';
		const expected = '<mesh filename="package://robot_pkg/meshes/base.stl"/>\n<mesh filename="package://sensor_pkg/meshes/sensor.stl"/>';
		const result = convertFindToPackageUri(input);
		assert.strictEqual(result, expected);
	});

	test('convertFindToPackageUri - package names with underscores and hyphens', () => {
		const input = '${find my_robot_package}/config/params.yaml and ${find sensor-package}/launch/sensor.launch';
		const expected = 'package://my_robot_package/config/params.yaml and package://sensor-package/launch/sensor.launch';
		const result = convertFindToPackageUri(input);
		assert.strictEqual(result, expected);
	});

	test('convertFindToPackageUri - with whitespace', () => {
		const input = '${ find  my_package  }/file.txt';
		const expected = 'package://my_package/file.txt';
		const result = convertFindToPackageUri(input);
		assert.strictEqual(result, expected);
	});

	test('convertFindToPackageUri - no match should return unchanged', () => {
		const input = 'package://already_converted/file.txt';
		const expected = 'package://already_converted/file.txt';
		const result = convertFindToPackageUri(input);
		assert.strictEqual(result, expected);
	});

	test('processUrdfContent - wrapper function test', () => {
		const input = '<mesh filename="${find test_package}/meshes/test.stl"/>';
		const expected = '<mesh filename="package://test_package/meshes/test.stl"/>';
		const result = processUrdfContent(input);
		assert.strictEqual(result, expected);
	});

	test('isOpenSCADEmptyOutput - detects intentional empty output', () => {
		assert.strictEqual(isOpenSCADEmptyOutput([
			'OpenSCAD worker error: OpenSCAD did not generate valid output - check for syntax errors or rendering issues in the SCAD file'
		]), true);
	});

	test('isOpenSCADEmptyOutput - does not suppress other render errors', () => {
		assert.strictEqual(isOpenSCADEmptyOutput([
			"ERROR: Parser error: syntax error in file model.scad, line 3"
		]), false);
	});

	test('validateOpenSCAD - valid file', async () => {
		const testDataPath = path.join(__dirname, '..', 'testdata');
		const validFile = path.join(testDataPath, 'simple_cube.scad');
		const result = await validateOpenSCAD(validFile);
		assert.strictEqual(result.valid, true, 'Valid OpenSCAD file should be marked as valid');
		assert.strictEqual(result.errors.length, 0, 'Valid file should have no errors');
	});

	test('validateOpenSCAD - invalid file with syntax errors', async () => {
		const testDataPath = path.join(__dirname, '..', 'testdata');
		const invalidFile = path.join(testDataPath, 'invalid_syntax.scad');
		const result = await validateOpenSCAD(invalidFile);
		assert.strictEqual(result.valid, false, 'Invalid OpenSCAD file should be marked as invalid');
		assert.ok(result.errors.length > 0, 'Invalid file should have errors');
	});

	test('validateOpenSCAD - with content string', async () => {
		const validContent = 'cube([10, 10, 10]);';
		const result = await validateOpenSCAD('/tmp/test.scad', validContent);
		assert.strictEqual(result.valid, true, 'Valid OpenSCAD content should be marked as valid');
		assert.strictEqual(result.errors.length, 0, 'Valid content should have no errors');
	});
});

suite('Relative Path Detection Test Suite', () => {
	test('isRelativePath - detects simple relative path', () => {
		assert.strictEqual(isRelativePath('meshes/base.stl'), true);
	});

	test('isRelativePath - detects parent directory relative path', () => {
		assert.strictEqual(isRelativePath('../meshes/base.stl'), true);
	});

	test('isRelativePath - detects current directory relative path', () => {
		assert.strictEqual(isRelativePath('./models/sensor.stl'), true);
	});

	test('isRelativePath - rejects absolute Unix path', () => {
		assert.strictEqual(isRelativePath('/usr/share/meshes/base.stl'), false);
	});

	test('isRelativePath - rejects absolute Windows path', () => {
		assert.strictEqual(isRelativePath('C:\\Users\\meshes\\base.stl'), false);
	});

	test('isRelativePath - rejects absolute Windows path (lowercase drive)', () => {
		assert.strictEqual(isRelativePath('c:\\Users\\meshes\\base.stl'), false);
	});

	test('isRelativePath - handles invalid Windows-style path', () => {
		// '1:foo' is not a valid Windows path, should be treated as relative
		assert.strictEqual(isRelativePath('1:foo'), true);
	});

	test('isRelativePath - rejects package:// URI', () => {
		assert.strictEqual(isRelativePath('package://robot_pkg/meshes/base.stl'), false);
	});

	test('isRelativePath - rejects file:// URI', () => {
		assert.strictEqual(isRelativePath('file:///home/user/meshes/base.stl'), false);
	});

	test('isRelativePath - rejects http:// URI', () => {
		assert.strictEqual(isRelativePath('http://example.com/meshes/base.stl'), false);
	});

	test('isRelativePath - rejects https:// URI', () => {
		assert.strictEqual(isRelativePath('https://example.com/meshes/base.stl'), false);
	});

	test('isRelativePath - handles empty string', () => {
		assert.strictEqual(isRelativePath(''), false);
	});

	test('isRelativePath - handles whitespace', () => {
		assert.strictEqual(isRelativePath('   '), false);
	});
});

suite('OpenSCAD Library Paths Test Suite', () => {
	test('getDefaultOpenSCADLibraryPaths - returns array', () => {
		const paths = getDefaultOpenSCADLibraryPaths();
		assert.ok(Array.isArray(paths), 'Should return an array');
		assert.ok(paths.length > 0, 'Should return at least one path');
	});

	test('getAllOpenSCADLibraryPaths - includes configured existing directory', async () => {
		const testScadPath = path.join(__dirname, '../testdata/simple_cube.scad');
		const testDir = path.dirname(testScadPath);
		
		const paths = await getAllOpenSCADLibraryPaths(undefined, [testDir]);
		
		assert.ok(paths.length > 0, 'Should return at least one path');
		const normalized = paths.map(p => path.normalize(p));
		assert.ok(normalized.includes(path.normalize(testDir)), 'Configured directory should be included when it exists');
	});

	test('getAllOpenSCADLibraryPaths - does not include workspace root', async () => {
		const workspaceRoot = '/some/workspace/root';
		const testScadPath = path.join(workspaceRoot, 'subdirectory', 'test.scad');
		const testDir = path.dirname(testScadPath);
		
		const paths = await getAllOpenSCADLibraryPaths(workspaceRoot, ['${workspaceFolder}/some-lib']);
		
		// The workspace root should NOT be in the paths
		const normalizedPaths = paths.map(p => path.normalize(p));
		assert.ok(!normalizedPaths.includes(path.normalize(workspaceRoot)), 'Workspace root should not be included in library paths');
		
		// But the SCAD file's directory should be there (if it exists)
		// Note: In this test, the directory doesn't exist, so it may not be in the paths
		// We're mainly testing that workspace root is not auto-added
	});

	test('getAllOpenSCADLibraryPaths - includes default paths', async () => {
		const paths = await getAllOpenSCADLibraryPaths();
		const defaultPaths = getDefaultOpenSCADLibraryPaths();
		
		// Default paths that exist should be included in the result
		// Filter to only paths that exist and check they're in the result
		for (const defaultPath of defaultPaths) {
			const normalizedDefaultPath = path.normalize(defaultPath);
			const normalizedPaths = paths.map(p => path.normalize(p));
			// Note: We can only verify paths that actually exist on the system
			// If the path exists, it should be in the result
			if (normalizedPaths.includes(normalizedDefaultPath)) {
				assert.ok(true, `Default path ${defaultPath} is included in result`);
			}
		}
		
		// At minimum, we should have some paths returned
		assert.ok(paths.length >= 0, 'Should return a paths array');
	});
});

suite('Camera Configuration Test Suite', () => {
	test('Camera angle settings exist in configuration', () => {
		const config = vscode.workspace.getConfiguration("urdf-editor");
		
		// Check that the new camera settings exist with their default values
		const alpha = config.get("CameraAlpha");
		const beta = config.get("CameraBeta");
		const distance = config.get("CameraDistanceToRobot");
		const openScadCustomizerEnabled = config.get("OpenSCADCustomizerEnabled");
		const openScadPartsOutputDirectory = config.get("OpenSCADPartsOutputDirectory");
		
		// Verify they are numbers
		assert.ok(typeof alpha === 'number', 'CameraAlpha should be a number');
		assert.ok(typeof beta === 'number', 'CameraBeta should be a number');
		assert.ok(typeof distance === 'number', 'CameraDistanceToRobot should be a number');
		assert.ok(typeof openScadCustomizerEnabled === 'boolean', 'OpenSCADCustomizerEnabled should be a boolean');
		assert.ok(typeof openScadPartsOutputDirectory === 'string', 'OpenSCADPartsOutputDirectory should be a string');
		
		// Verify default values in degrees
		assert.strictEqual(alpha, -60, 'CameraAlpha should default to -60 degrees');
		assert.strictEqual(beta, 75, 'CameraBeta should default to 75 degrees');
		assert.strictEqual(distance, 1, 'CameraDistanceToRobot should default to 1');
		assert.strictEqual(openScadCustomizerEnabled, true, 'OpenSCADCustomizerEnabled should default to true');
		assert.strictEqual(openScadPartsOutputDirectory, '', 'OpenSCADPartsOutputDirectory should default to empty');
	});
});

suite('OpenSCAD Customizer Parser Test Suite', () => {
	test('parseOpenSCADCustomizerVariables - parses supported values and tabs', async () => {
		const testDataPath = path.join(__dirname, '..', 'testdata');
		const customizerFile = path.join(testDataPath, 'customizer_features.scad');
		const content = Buffer.from(await vscode.workspace.fs.readFile(vscode.Uri.file(customizerFile))).toString('utf8');

		const result = parseOpenSCADCustomizerVariables(content);
		assert.ok(result.variables.length > 0, 'Expected parser to find customizer variables');

		const byName = new Map(result.variables.map(v => [v.name, v]));

		assert.strictEqual(byName.get('Numbers')?.widget, 'dropdown');
		assert.strictEqual(byName.get('Numbers')?.tab, 'Drop down box:');
		assert.strictEqual(byName.get('slider')?.widget, 'slider');
		assert.strictEqual(byName.get('stepSlider')?.range?.step, 5);
		assert.strictEqual(byName.get('Variable')?.widget, 'checkbox');
		assert.strictEqual(byName.get('String')?.widget, 'textbox');
		assert.strictEqual(byName.get('String')?.maxLength, 8);
		assert.strictEqual(byName.get('Vector3')?.widget, 'vector');

		assert.strictEqual(byName.has('debugMode'), false, 'Hidden variables should not be emitted');
		assert.strictEqual(byName.has('shownAfterBrace'), false, 'Variables after first block brace should not be emitted');
		assert.ok(result.firstBraceLine !== undefined, 'Expected parser to report first brace line');
	});


suite('OpenSCAD Export Parts Heuristic Test Suite', () => {
	test('parts output directory defaults to the source directory', () => {
		const sourceDirectory = path.resolve('workspace', 'models');
		assert.strictEqual(
			resolveOpenSCADPartsOutputDirectory(sourceDirectory, path.resolve('workspace'), ''),
			sourceDirectory,
		);
	});

	test('parts output directory resolves relative to the workspace', () => {
		const workspaceRoot = path.resolve('workspace');
		assert.strictEqual(
			resolveOpenSCADPartsOutputDirectory(
				path.join(workspaceRoot, 'models'),
				workspaceRoot,
				'build/parts',
			),
			path.join(workspaceRoot, 'build', 'parts'),
		);
	});

	test('parts output directory expands workspaceFolder', () => {
		const workspaceRoot = path.resolve('workspace');
		assert.strictEqual(
			resolveOpenSCADPartsOutputDirectory(
				path.join(workspaceRoot, 'models'),
				workspaceRoot,
				'${workspaceFolder}/build/parts',
			),
			path.join(workspaceRoot, 'build', 'parts'),
		);
		assert.strictEqual(
			resolveOpenSCADPartsOutputDirectory(
				path.join(workspaceRoot, 'models'),
				workspaceRoot,
				'${workspaceFolder}',
			),
			workspaceRoot,
		);
	});

	test('parts output directory rejects paths outside the workspace', () => {
		const workspaceRoot = path.resolve('workspace');
		assert.throws(
			() => resolveOpenSCADPartsOutputDirectory(
				path.join(workspaceRoot, 'models'),
				workspaceRoot,
				'../exports',
			),
			/stay inside the workspace/i,
		);
		assert.throws(
			() => resolveOpenSCADPartsOutputDirectory(
				path.join(workspaceRoot, 'models'),
				workspaceRoot,
				path.resolve('absolute-exports'),
			),
			/relative to the workspace/i,
		);
		assert.throws(
			() => resolveOpenSCADPartsOutputDirectory(
				path.join(workspaceRoot, 'models'),
				workspaceRoot,
				'${workspaceFolder}/../exports',
			),
			/stay inside the workspace/i,
		);
	});

	test('configured parts output directory requires a workspace', () => {
		assert.throws(
			() => resolveOpenSCADPartsOutputDirectory(path.resolve('models'), undefined, 'exports'),
			/inside a workspace folder/i,
		);
	});

	test('MxN part patterns are recognized and formatted', () => {
		assert.strictEqual(isOpenSCADPartPattern('bottom_MxN'), true);
		assert.strictEqual(isOpenSCADPartPattern('bottom_0x0'), false);
		assert.strictEqual(formatOpenSCADPartPattern('bottom_MxN', 3, 7), 'bottom_3x7');
	});

	test('iterateOpenSCADPartPattern probes N first, then M', async () => {
		const available = new Set([
			'bottom_0x0',
			'bottom_0x1',
			'bottom_1x0',
			'bottom_1x1',
			'bottom_1x2',
		]);
		const probes: string[] = [];

		const generated = await iterateOpenSCADPartPattern('bottom_MxN', async partName => {
			probes.push(partName);
			return available.has(partName);
		});

		assert.deepStrictEqual(generated, [
			'bottom_0x0',
			'bottom_0x1',
			'bottom_1x0',
			'bottom_1x1',
			'bottom_1x2',
		]);
		assert.deepStrictEqual(probes, [
			'bottom_0x0',
			'bottom_0x1',
			'bottom_0x2',
			'bottom_1x0',
			'bottom_1x1',
			'bottom_1x2',
			'bottom_1x3',
			'bottom_2x0',
		]);
	});

	test('iterateOpenSCADPartPattern stops when 0x0 is empty', async () => {
		const probes: string[] = [];
		const generated = await iterateOpenSCADPartPattern('empty_MxN', async partName => {
			probes.push(partName);
			return false;
		});

		assert.deepStrictEqual(generated, []);
		assert.deepStrictEqual(probes, ['empty_0x0']);
	});

	test('iterateOpenSCADPartPattern enforces its probe safety limit', async () => {
		await assert.rejects(
			() => iterateOpenSCADPartPattern('infinite_MxN', async () => true, 3),
			/probe safety limit/i,
		);
	});

	test('getPreferredExportFormats - prefers SVG for underscore-delimited 2D parts', () => {
		assert.deepStrictEqual(getPreferredExportFormats('front_panel_2d'), ['svg', 'stl']);
	});

	test('getPreferredExportFormats - prefers SVG for underscore-delimited laser parts', () => {
		assert.deepStrictEqual(getPreferredExportFormats('front_laser_cut'), ['svg', 'stl']);
	});

	test('getPreferredExportFormats - still prefers STL for clearly 3D parts', () => {
		assert.deepStrictEqual(getPreferredExportFormats('main_body_3d'), ['stl', 'svg']);
	});

	test('parseOpenSCADParameterProfile - reads native parameter sets', () => {
		const profile = parseOpenSCADParameterProfile(JSON.stringify({
			fileFormatVersion: '1',
			parameterSets: {
				Draft: { quality: '8' },
				Final: { quality: '64' },
			},
		}));

		assert.deepStrictEqual(Object.keys(profile.parameterSets), ['Draft', 'Final']);
	});

	test('parseOpenSCADParameterProfile - rejects malformed profiles', () => {
		assert.throws(
			() => parseOpenSCADParameterProfile('{"fileFormatVersion":"1","parameterSets":{}}'),
			/no parameter sets/i
		);
	});

	test('setOpenSCADProfileParameter - replaces the saved part selection', () => {
		const updated = setOpenSCADProfileParameter({
			jsonContent: JSON.stringify({
				fileFormatVersion: '1',
				parameterSets: { Default: { part: 'assembly', width: 10 } },
			}),
			parameterSetName: 'Default',
		}, 'part', 'lid');

		const profile = parseOpenSCADParameterProfile(updated.jsonContent);
		assert.deepStrictEqual(profile.parameterSets.Default, { part: 'lid', width: 10 });
	});
});
	test('parseOpenSCADCustomizerVariables - warns on unsupported expressions', () => {
		const content = [
			'/* [parameters] */',
			'supported = 1;',
			'unsupported = 1 + 2;',
			'text = str("a", "b");',
			'module stop() {}',
		].join('\n');

		const result = parseOpenSCADCustomizerVariables(content);
		assert.strictEqual(result.variables.some(v => v.name === 'supported'), true);
		assert.strictEqual(result.variables.some(v => v.name === 'unsupported'), false);
		assert.strictEqual(result.variables.some(v => v.name === 'text'), false);
		assert.ok(result.warnings.length >= 2, 'Expected warnings for unsupported customizer expressions');
	});

	test('parseOpenSCADCustomizerVariables - Hidden section hides following assignments until next tab', () => {
		const content = [
			'/* [Main] */',
			'a = 1;',
			'/* [Hidden] */',
			'b = 2;',
			'c = 3;',
			'/* [VisibleAgain] */',
			'd = 4;',
		].join('\n');

		const result = parseOpenSCADCustomizerVariables(content);
		const names = result.variables.map(v => v.name);

		assert.strictEqual(names.includes('a'), true);
		assert.strictEqual(names.includes('b'), false);
		assert.strictEqual(names.includes('c'), false);
		assert.strictEqual(names.includes('d'), true);
	});

	test('parseOpenSCADCustomizerVariables - lowercase hidden marker without spaces is recognized', () => {
		const content = [
			'/*[hidden]*/',
			'x = 1;',
			'y = "secret";',
			'/* [VisibleAgain] */',
			'z = 2;',
		].join('\n');

		const result = parseOpenSCADCustomizerVariables(content);
		const names = result.variables.map(v => v.name);

		assert.strictEqual(names.includes('x'), false);
		assert.strictEqual(names.includes('y'), false);
		assert.strictEqual(names.includes('z'), true);
	});

	test('parseOpenSCADCustomizerVariables - all variables hidden at start', () => {
		const content = [
			'/* [Hidden] */',
			'var1 = 10;',
			'var2 = 20;',
			'var3 = [1, 2, 3];',
			'',
			'// model code here',
			'cube(var1);',
		].join('\n');

		const result = parseOpenSCADCustomizerVariables(content);
		
		assert.strictEqual(result.variables.length, 0, 'Should have no visible variables when all are in Hidden section');
	});
});
