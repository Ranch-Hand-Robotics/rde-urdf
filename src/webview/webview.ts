import * as BABYLON from 'babylonjs';
import * as Materials from 'babylonjs-materials';
import * as urdf from '@ranchhandrobotics/babylon_ros';
import * as ColladaFileLoader from '@polyhobbyist/babylon-collada-loader';
import * as GUI from 'babylonjs-gui';

// Get access to the VS Code API from within the webview context
let vscode : any | undefined = undefined;

// @ts-ignore
if (typeof acquireVsCodeApi !== 'undefined') {

  // @ts-ignore
  vscode = acquireVsCodeApi();
}

let currentRobotScene : urdf.RobotScene | undefined = undefined;

type CustomizerValue = string | number | boolean | number[];

interface OpenSCADParameterProfile {
  fileFormatVersion: '1';
  parameterSets: Record<string, Record<string, CustomizerValue>>;
}

interface CustomizerOption {
  label?: string;
  value: string | number;
}

interface CustomizerVariable {
  name: string;
  valueType: 'string' | 'number' | 'boolean' | 'vector';
  defaultValue: CustomizerValue;
  tab: string;
  description?: string;
  widget: 'dropdown' | 'slider' | 'checkbox' | 'spinbox' | 'textbox' | 'vector';
  options?: CustomizerOption[];
  range?: {
    min?: number;
    max?: number;
    step?: number;
  };
  maxLength?: number;
}

interface CustomizerParseWarning {
  line: number;
  message: string;
}

interface CustomizerModelPayload {
  variables: CustomizerVariable[];
  warnings: CustomizerParseWarning[];
}

function parseCustomizerFallback(scadText: string): CustomizerModelPayload | undefined {
  const parser = (urdf as any).parseOpenSCADCustomizer
    || (urdf as any).parseOpenSCADCustomizerVariables;

  if (typeof parser !== 'function') {
    return undefined;
  }

  try {
    const parsed = parser(scadText, 'model.scad') || parser(scadText);
    if (!parsed || !Array.isArray(parsed.variables)) {
      return undefined;
    }

    return {
      variables: parsed.variables,
      warnings: Array.isArray(parsed.warnings) ? parsed.warnings : []
    };
  } catch {
    return undefined;
  }
}

let currentCustomizerModel: CustomizerModelPayload | undefined;
let currentCustomizerValues: Record<string, CustomizerValue> = {};
let currentCustomizerParameterSetName = 'Default';
let customizerAutoPreview = true;
let customizerEnabled = false;
let customizerDebounceHandle: number | undefined;

function createOpenSCADParameterProfile(): OpenSCADParameterProfile {
  return {
    fileFormatVersion: '1',
    parameterSets: {
      [currentCustomizerParameterSetName]: { ...currentCustomizerValues }
    }
  };
}

function parseOpenSCADParameterProfile(jsonContent: string): OpenSCADParameterProfile {
  let parsed: unknown;
  try {
    parsed = JSON.parse(jsonContent);
  } catch (error) {
    throw new Error(`Invalid JSON: ${error instanceof Error ? error.message : String(error)}`);
  }

  if (!parsed || typeof parsed !== 'object' || Array.isArray(parsed)) {
    throw new Error('The profile must be a JSON object.');
  }

  const profile = parsed as Record<string, unknown>;
  if (profile.fileFormatVersion !== '1') {
    throw new Error('Unsupported or missing OpenSCAD profile fileFormatVersion.');
  }
  if (!profile.parameterSets || typeof profile.parameterSets !== 'object' || Array.isArray(profile.parameterSets)) {
    throw new Error('The profile must contain a parameterSets object.');
  }

  const parameterSets = profile.parameterSets as Record<string, unknown>;
  const names = Object.keys(parameterSets);
  if (names.length === 0) {
    throw new Error('The profile does not contain any parameter sets.');
  }

  const selected = parameterSets[names[0]];
  if (!selected || typeof selected !== 'object' || Array.isArray(selected)) {
    throw new Error(`Parameter set '${names[0]}' must be an object.`);
  }

  return {
    fileFormatVersion: '1',
    parameterSets: {
      [names[0]]: selected as Record<string, CustomizerValue>
    }
  };
}

function saveCustomizerProfile(): void {
  const profile = createOpenSCADParameterProfile();
  const blob = new Blob([JSON.stringify(profile, null, 2) + '\n'], { type: 'application/json' });
  const url = URL.createObjectURL(blob);
  const link = document.createElement('a');
  const modelName = (document.getElementById('fileInfo')?.textContent || 'openscad')
    .split(/[\\/]/).pop()?.replace(/\.scad$/i, '') || 'openscad';
  link.href = url;
  link.download = `${modelName}-profile.json`;
  link.click();
  URL.revokeObjectURL(url);
}

function loadCustomizerProfile(file: File): void {
  void file.text().then(jsonContent => {
    const profile = parseOpenSCADParameterProfile(jsonContent);
    currentCustomizerParameterSetName = Object.keys(profile.parameterSets)[0];
    const values = Object.values(profile.parameterSets)[0];
    const allowedNames = new Set(currentCustomizerModel?.variables.map(variable => variable.name) ?? []);
    const applicableValues = Object.fromEntries(
      Object.entries(values).filter(([name]) => allowedNames.has(name))
    ) as Record<string, CustomizerValue>;

    currentCustomizerValues = { ...currentCustomizerValues, ...applicableValues };
    if (currentCustomizerModel) {
      renderCustomizer(currentCustomizerModel, currentCustomizerValues, customizerEnabled, customizerAutoPreview);
    }
    vscode?.postMessage({
      command: 'openscadCustomizerSetValues',
      values: currentCustomizerValues,
      autoPreview: customizerAutoPreview,
      applyNow: true
    });
  }).catch(error => {
    vscode?.postMessage({
      command: 'error',
      text: `Unable to load OpenSCAD profile: ${error instanceof Error ? error.message : String(error)}`
    });
  });
}

function setErrorOverlay(errorText?: string) {
  const overlay = document.getElementById('openscadErrorOverlay');
  const textElement = document.getElementById('openscadErrorText');

  if (!overlay || !textElement) {
    return;
  }

  const normalized = (errorText ?? '').trim();
  if (normalized.length === 0) {
    overlay.classList.remove('visible');
    textElement.textContent = '';
    return;
  }

  textElement.textContent = normalized;
  overlay.classList.add('visible');
}

function forceCanvasRelayout() {
  if (!currentRobotScene?.engine) {
    return;
  }

  // Wait for DOM/CSS layout to settle, then resize Babylon engine.
  requestAnimationFrame(() => {
    currentRobotScene?.engine?.resize();
    // One extra frame improves reliability with flexbox transitions.
    requestAnimationFrame(() => currentRobotScene?.engine?.resize());
  });
}

function debounceCustomizerApply() {
  if (!customizerAutoPreview) {
    return;
  }

  if (customizerDebounceHandle) {
    window.clearTimeout(customizerDebounceHandle);
  }

  customizerDebounceHandle = window.setTimeout(() => {
    vscode?.postMessage({
      command: 'openscadCustomizerSetValues',
      values: currentCustomizerValues,
      autoPreview: customizerAutoPreview,
      applyNow: true
    });
  }, 350);
}

function createScalarInput(variable: CustomizerVariable, value: CustomizerValue): HTMLElement {
  let input: HTMLInputElement | HTMLSelectElement;

  if (variable.widget === 'dropdown' && variable.options && variable.options.length > 0) {
    const select = document.createElement('select');
    for (const option of variable.options) {
      const opt = document.createElement('option');
      opt.value = `${option.value}`;
      opt.textContent = option.label || `${option.value}`;
      select.appendChild(opt);
    }
    select.value = `${value}`;
    select.addEventListener('change', () => {
      currentCustomizerValues[variable.name] = variable.valueType === 'number'
        ? Number(select.value)
        : select.value;
      debounceCustomizerApply();
    });
    input = select;
  } else {
    const textInput = document.createElement('input');
    input = textInput;

    switch (variable.widget) {
      case 'slider':
        textInput.type = 'range';
        if (variable.range?.min !== undefined) textInput.min = `${variable.range.min}`;
        if (variable.range?.max !== undefined) textInput.max = `${variable.range.max}`;
        if (variable.range?.step !== undefined) textInput.step = `${variable.range.step}`;
        textInput.value = `${value}`;

        const sliderWrapper = document.createElement('div');
        sliderWrapper.style.display = 'grid';
        sliderWrapper.style.gridTemplateColumns = '1fr auto';
        sliderWrapper.style.alignItems = 'center';
        sliderWrapper.style.gap = '8px';

        const sliderValue = document.createElement('span');
        sliderValue.textContent = textInput.value;
        sliderValue.style.minWidth = '3ch';
        sliderValue.style.textAlign = 'right';
        sliderValue.style.fontSize = '12px';
        sliderValue.style.opacity = '0.9';

        const updateSliderValue = () => {
          sliderValue.textContent = textInput.value;
          currentCustomizerValues[variable.name] = Number(textInput.value);
          debounceCustomizerApply();
        };

        textInput.addEventListener('input', updateSliderValue);
        textInput.addEventListener('change', updateSliderValue);

        sliderWrapper.appendChild(textInput);
        sliderWrapper.appendChild(sliderValue);
        return sliderWrapper;
      case 'checkbox':
        textInput.type = 'checkbox';
        textInput.checked = Boolean(value);
        textInput.style.width = 'auto';
        textInput.addEventListener('change', () => {
          currentCustomizerValues[variable.name] = textInput.checked;
          debounceCustomizerApply();
        });
        break;
      case 'spinbox':
        textInput.type = 'number';
        if (variable.range?.min !== undefined) textInput.min = `${variable.range.min}`;
        if (variable.range?.max !== undefined) textInput.max = `${variable.range.max}`;
        if (variable.range?.step !== undefined) textInput.step = `${variable.range.step}`;
        textInput.value = `${value}`;
        textInput.addEventListener('change', () => {
          currentCustomizerValues[variable.name] = Number(textInput.value);
          debounceCustomizerApply();
        });
        break;
      default:
        textInput.type = 'text';
        if (variable.maxLength !== undefined) {
          textInput.maxLength = variable.maxLength;
        }
        textInput.value = `${value}`;
        textInput.addEventListener('change', () => {
          currentCustomizerValues[variable.name] = textInput.value;
          debounceCustomizerApply();
        });
        break;
    }
  }

  input.setAttribute('data-customizer-name', variable.name);
  return input;
}

function createVectorInput(variable: CustomizerVariable, value: CustomizerValue): HTMLElement {
  const wrapper = document.createElement('div');
  wrapper.style.display = 'grid';
  wrapper.style.gridTemplateColumns = 'repeat(4, minmax(40px, 1fr))';
  wrapper.style.gap = '4px';

  const vector = Array.isArray(value) ? value.slice(0, 4) : (Array.isArray(variable.defaultValue) ? variable.defaultValue.slice(0, 4) : [0]);

  for (let i = 0; i < vector.length; i++) {
    const input = document.createElement('input');
    input.type = 'number';
    if (variable.range?.min !== undefined) input.min = `${variable.range.min}`;
    if (variable.range?.max !== undefined) input.max = `${variable.range.max}`;
    if (variable.range?.step !== undefined) input.step = `${variable.range.step}`;
    input.value = `${vector[i]}`;
    input.setAttribute('data-customizer-name', variable.name);
    input.setAttribute('data-customizer-vector-index', `${i}`);
    input.addEventListener('change', () => {
      const current = Array.isArray(currentCustomizerValues[variable.name])
        ? [...(currentCustomizerValues[variable.name] as number[])]
        : [...vector];
      current[i] = Number(input.value);
      currentCustomizerValues[variable.name] = current;
      debounceCustomizerApply();
    });
    wrapper.appendChild(input);
  }

  return wrapper;
}

function renderCustomizer(model: CustomizerModelPayload, overrides: Record<string, CustomizerValue>, enabled: boolean, autoPreview: boolean) {
  const pane = document.getElementById('customizerPane');
  const variablesContainer = document.getElementById('customizerVariables');
  const autoPreviewInput = document.getElementById('customizerAutoPreview') as HTMLInputElement | null;

  if (!pane || !variablesContainer || !autoPreviewInput) {
    return;
  }

  const hasCustomizableContent = enabled && Array.isArray(model.variables) && model.variables.length > 0;
  const wasVisible = pane.classList.contains('visible');

  pane.classList.toggle('visible', hasCustomizableContent);
  if (wasVisible !== hasCustomizableContent) {
    forceCanvasRelayout();
  }

  if (!hasCustomizableContent) {
    variablesContainer.innerHTML = '';
    currentCustomizerModel = undefined;
    currentCustomizerValues = {};
    return;
  }

  currentCustomizerModel = model;
  currentCustomizerValues = {};
  customizerAutoPreview = autoPreview;
  autoPreviewInput.checked = autoPreview;

  variablesContainer.innerHTML = '';

  const grouped = new Map<string, CustomizerVariable[]>();
  for (const variable of model.variables) {
    const tab = variable.tab || 'parameters';
    if (!grouped.has(tab)) {
      grouped.set(tab, []);
    }
    grouped.get(tab)?.push(variable);
  }

  for (const [tabName, variables] of grouped) {
    const tabTitle = document.createElement('div');
    tabTitle.className = 'customizer-tab-title';
    tabTitle.textContent = tabName;
    variablesContainer.appendChild(tabTitle);

    for (const variable of variables) {
      const field = document.createElement('div');
      field.className = 'customizer-field';

      const label = document.createElement('label');
      label.textContent = variable.description
        ? `${variable.name} — ${variable.description}`
        : variable.name;
      field.appendChild(label);

      const value = overrides[variable.name] ?? variable.defaultValue;
      currentCustomizerValues[variable.name] = value;

      if (variable.widget === 'vector' || variable.valueType === 'vector') {
        field.appendChild(createVectorInput(variable, value));
      } else {
        field.appendChild(createScalarInput(variable, value));
      }

      variablesContainer.appendChild(field);
    }
  }
}

function resetCustomizerValues() {
  if (!currentCustomizerModel) {
    return;
  }

  for (const variable of currentCustomizerModel.variables) {
    currentCustomizerValues[variable.name] = variable.defaultValue;
  }

  renderCustomizer(currentCustomizerModel, currentCustomizerValues, customizerEnabled, customizerAutoPreview);
}

function clear3DFile() {
  if (!currentRobotScene) {
    return;
  }

  currentRobotScene.clearAxisGizmos();
  currentRobotScene.clearRotationGizmos();
  currentRobotScene.clearStatus();
  currentRobotScene.currentRobot?.dispose();
  currentRobotScene.currentRobot = undefined;
}

async function apply3DFile(filename: string, stlAutoScale?: boolean, reframe = false) {
  if (currentRobotScene === undefined) {
    return;
  }

  const hadExistingRobot = Boolean(currentRobotScene.currentRobot);

  currentRobotScene.clearAxisGizmos();
  currentRobotScene.clearRotationGizmos();
  currentRobotScene.clearStatus();

  if (currentRobotScene.currentRobot) {
    currentRobotScene.currentRobot.dispose();
    currentRobotScene.currentRobot = undefined;
  }

  vscode?.postMessage({
    command: "trace",
    text: `loading 3D file ${filename}`,
  });

  try {
    if (currentRobotScene.scene) {
      const cleanFilename = filename.split('#')[0].split('?')[0];
      const lowerFilename = cleanFilename.toLowerCase();

      let scale = BABYLON.Vector3.One();
      if (lowerFilename.endsWith('.glb') || lowerFilename.endsWith('.gltf')) {
        // OpenSCAD exports GLB in mm, while the robot scene is in meters.
        scale = new BABYLON.Vector3(0.001, 0.001, 0.001);
      }

      const mesh = new urdf.Mesh(filename, scale);
      mesh.setLoadCompleteCallback(() => {
        let usesMillimeters = lowerFilename.endsWith('.glb') || lowerFilename.endsWith('.gltf');
        let stlScale = 1;
        if (lowerFilename.endsWith('.stl') && mesh.meshes?.length && mesh.transform) {
          if (stlAutoScale === undefined) {
            // OpenSCAD previews keep their existing scale-down rule.
            const MM_DETECTION_THRESHOLD = 1.0;
            let maxHalfExtent = 0;
            for (const part of mesh.meshes) {
              part.computeWorldMatrix(true);
              const ext = part.getBoundingInfo().boundingBox.extendSizeWorld;
              maxHalfExtent = Math.max(maxHalfExtent, Math.abs(ext.x), Math.abs(ext.y), Math.abs(ext.z));
            }
            usesMillimeters = maxHalfExtent > MM_DETECTION_THRESHOLD;
            if (usesMillimeters) {
              stlScale = 0.001;
            }
            vscode?.postMessage({
              command: "trace",
              text: usesMillimeters
                ? `STL auto-scale: file is in millimeters (max half-extent ${maxHalfExtent.toFixed(3)} units), applying 0.001 scale factor`
                : `STL auto-scale: file is already in meters (max half-extent ${maxHalfExtent.toFixed(3)} units), no scale factor applied`,
            });
          } else {
            let min = new BABYLON.Vector3(Infinity, Infinity, Infinity);
            let max = new BABYLON.Vector3(-Infinity, -Infinity, -Infinity);
            for (const part of mesh.meshes) {
              part.computeWorldMatrix(true);
              const bounds = part.getBoundingInfo().boundingBox;
              min = BABYLON.Vector3.Minimize(min, bounds.minimumWorld);
              max = BABYLON.Vector3.Maximize(max, bounds.maximumWorld);
            }
            const size = max.subtract(min);
            const maxDimension = Math.max(size.x, size.y, size.z);
            if (stlAutoScale && maxDimension > 0 && maxDimension < 0.001) {
              stlScale = 1000;
            }
            const scaleLabel = !stlAutoScale ? 'Auto scale: off' : stlScale === 1 ? 'Auto scale: unchanged' : `Auto scale: x${stlScale}`;
            const dimensions = [size.x, size.y, size.z].map(value => Number((value * stlScale).toPrecision(4)));
            const sizeLabel = `${dimensions.join(' × ')} m (X/Y/Z) | ${scaleLabel}`;
            vscode?.postMessage({ command: "trace", text: `STL auto-scale: ${sizeLabel}` });
          }
          if (stlScale !== 1) {
            mesh.transform.scaling.setAll(stlScale);
            mesh.transform.computeWorldMatrix(true);
            for (const part of mesh.meshes) {
              part.computeWorldMatrix(true);
            }
          }
        }

        currentRobotScene?.frameModel();
        if (reframe) {
          currentRobotScene?.resetCamera();
        }

        // OpenSCAD standalone meshes are often small (mm -> m scaling). Keep
        // camera close enough that debug modifier geometry (# / %) is clearly visible.
        // Apply this only on first load to avoid resetting user zoom on refresh.
        if (currentRobotScene?.camera &&
            !hadExistingRobot &&
            usesMillimeters) {
          currentRobotScene.camera.minZ = 0.0001;
          currentRobotScene.camera.maxZ = Math.max(currentRobotScene.camera.maxZ, 1000);
          currentRobotScene.camera.radius = Math.min(currentRobotScene.camera.radius, 0.15);
        }
      });

      currentRobotScene.currentRobot = new urdf.Robot();

      const visual = new urdf.Visual();
      // Preserve embedded GLB/GLTF materials; only apply fallback material to legacy formats.
      if (!lowerFilename.endsWith('.glb') && !lowerFilename.endsWith('.gltf')) {
        visual.material = new urdf.Material();
        visual.material.name = "default";
        visual.material.color = new BABYLON.Color4(.8, .8, .8, 1); // Bright white for STL/DAE/OBJ
      }
      visual.geometry = mesh;

      const link = new urdf.Link();
      link.visuals.push(visual);

      currentRobotScene.currentRobot.links.set("base_link", link);
      currentRobotScene.currentRobot.create(currentRobotScene.scene);
    }
  } catch (err: any) {
    setErrorOverlay(err?.stack || err?.message || String(err));
    vscode?.postMessage({
      command: "error",
      text: err.message,
    });
    return;
  }

  vscode?.postMessage({
    command: "trace",
    text: `loaded 3D file ${filename}`, 
  });
}

// Main function that gets executed once the webview DOM loads
async function main() {
  const canvas = document.getElementById("renderCanvas");
  const canvasElement = canvas as unknown as HTMLCanvasElement;

  currentRobotScene = new urdf.RobotScene();
  currentRobotScene.createScene(canvasElement);
  if (currentRobotScene.scene === undefined || currentRobotScene.engine === undefined) {
    return;
  }

  // babylon_ros 0.6.3 briefly enables its mirror plane during scene creation.
  // Hide it before the first frame; the colors message can explicitly enable
  // it later when MirrorReflectivity is greater than zero.
  const initialMirrorGround = currentRobotScene.scene.getMeshByName("mirrorGround");
  if (initialMirrorGround) {
    initialMirrorGround.setEnabled(false);
    initialMirrorGround.isVisible = false;
    initialMirrorGround.visibility = 0;
  }

  currentRobotScene.createUI();
  
  currentRobotScene.engine.runRenderLoop(function () {
    if (currentRobotScene !== undefined && currentRobotScene.scene !== undefined) {
      currentRobotScene.scene.render();
    }
  });
  
  currentRobotScene.engine.resize();

  const customizerApplyButton = document.getElementById('customizerApply');
  const customizerResetButton = document.getElementById('customizerReset');
  const customizerSaveButton = document.getElementById('customizerSave');
  const customizerLoadButton = document.getElementById('customizerLoad');
  const customizerExportButton = document.getElementById('customizerExport');
  const customizerProfileFile = document.getElementById('customizerProfileFile') as HTMLInputElement | null;
  const customizerAutoPreviewInput = document.getElementById('customizerAutoPreview') as HTMLInputElement | null;
  const errorDismissButton = document.getElementById('openscadErrorClose') as HTMLButtonElement | null;

  customizerApplyButton?.addEventListener('click', () => {
    vscode?.postMessage({
      command: 'openscadCustomizerSetValues',
      values: currentCustomizerValues,
      autoPreview: customizerAutoPreview,
      applyNow: true
    });
  });

  customizerResetButton?.addEventListener('click', () => {
    resetCustomizerValues();
    vscode?.postMessage({
      command: 'openscadCustomizerReset'
    });
  });

  customizerSaveButton?.addEventListener('click', () => {
    saveCustomizerProfile();
  });

  customizerLoadButton?.addEventListener('click', () => {
    customizerProfileFile?.click();
  });

  customizerExportButton?.addEventListener('click', () => {
    vscode?.postMessage({
      command: 'openscadCustomizerExport',
      jsonContent: JSON.stringify(createOpenSCADParameterProfile()),
      parameterSetName: currentCustomizerParameterSetName
    });
  });

  customizerProfileFile?.addEventListener('change', () => {
    const file = customizerProfileFile.files?.[0];
    if (file) {
      loadCustomizerProfile(file);
    }
    customizerProfileFile.value = '';
  });

  customizerAutoPreviewInput?.addEventListener('change', () => {
    customizerAutoPreview = customizerAutoPreviewInput.checked;
    vscode?.postMessage({
      command: 'openscadCustomizerSetAutoPreview',
      value: customizerAutoPreview
    });

    if (customizerAutoPreview) {
      debounceCustomizerApply();
    }
  });

  errorDismissButton?.addEventListener('click', () => {
    setErrorOverlay();
  });
  
  window.addEventListener("resize", function () {
    if (currentRobotScene !== undefined && currentRobotScene.engine !== undefined) {
      currentRobotScene.engine.resize();
    }
  });  

  window.addEventListener('message', event => {
    if (currentRobotScene === undefined) {
      return;
    }
    
    const message = event.data; // The JSON data our extension sent
    switch (message.command) {
        case 'view3DFile':
          setErrorOverlay();
          apply3DFile(message.filename, message.stlAutoScale, message.reframe);
        break;
        case 'clear3DFile':
          clear3DFile();
        break;
        case 'urdf':
          setErrorOverlay();
          currentRobotScene.applyURDF(message.urdf);
        break;
        case 'previewFile':
        vscode.setState({
          previewFile: message.previewFile,
          customizerValues: currentCustomizerValues,
          customizerAutoPreview: customizerAutoPreview
        });
        break;

        case 'openscadCustomizerModel':
          {
            let modelPayload: CustomizerModelPayload =
              message.model || { variables: [], warnings: [] };
            const warnings = [...(modelPayload.warnings ?? [])];
            let enabled = Boolean(message.enabled);

            if (
              !enabled
              && (!Array.isArray(modelPayload.variables)
                || modelPayload.variables.length === 0)
              && typeof message.scadText === 'string'
              && message.scadText.length > 0
            ) {
              const fallbackModel = parseCustomizerFallback(message.scadText);
              for (const warning of fallbackModel?.warnings ?? []) {
                if (!warnings.some(existing => existing.line === warning.line && existing.message === warning.message)) {
                  warnings.push(warning);
                }
              }
              if (fallbackModel && fallbackModel.variables.length > 0) {
                modelPayload = fallbackModel;
                enabled = true;
              }
            }

            const indicator = document.getElementById('customizerWarningIndicator');
            if (indicator) {
              indicator.hidden = warnings.length === 0;
            }
            for (const warning of warnings) {
              const location = warning.line > 0 ? ` (line ${warning.line})` : '';
              vscode?.postMessage({
                command: 'trace',
                text: `OpenSCAD Customizer warning${location}: ${warning.message}`
              });
            }

            customizerEnabled = enabled;
            renderCustomizer(
              modelPayload,
              message.overrides || {},
              customizerEnabled,
              message.autoPreview ?? true
            );
          }
          break;

        case 'openscadCustomizerResetValues':
          resetCustomizerValues();
        break;
        case 'error':
          setErrorOverlay(message.text || 'OpenSCAD render failed.');
        break;
        case 'clearErrorOverlay':
          setErrorOverlay();
        break;
        case 'colors':
          if (currentRobotScene.camera && currentRobotScene.ground && currentRobotScene.scene) {
            // Use new API methods if available, otherwise fall back to direct property access
            const robotSceneAny = currentRobotScene as any;
            
            // Set default camera position using new API
            robotSceneAny.setDefaultCameraPosition({
              alpha: message.defaultCameraAlpha,
              beta: message.defaultCameraBeta,
              radius: message.defaultCameraRadius
            });

            // Keep the user's current camera pose intact on live preview refreshes.
            // The configured camera values are defaults for reset / first load only.
            if (!currentRobotScene.hasBeenFramed) {
              currentRobotScene.camera.alpha = message.defaultCameraAlpha;
              currentRobotScene.camera.beta = message.defaultCameraBeta;

              if (typeof robotSceneAny.setCameraRadius === 'function') {
                robotSceneAny.setCameraRadius(message.cameraRadius);
              } else {
                currentRobotScene.camera.radius = message.cameraRadius;
              }
            }

            if (typeof robotSceneAny.setBackgroundColor === 'function') {
              robotSceneAny.setBackgroundColor(message.backgroundColor);
            } else {
              currentRobotScene.scene.clearColor = BABYLON.Color4.FromHexString(message.backgroundColor);
            }
            
            if (typeof robotSceneAny.setGridProperties === 'function') {
              // Grid colors are flipped on purpose in the original implementation
              robotSceneAny.setGridProperties({
                lineColor: message.gridMainColor,
                mainColor: message.gridLineColor,
                minorOpacity: parseFloat(message.gridMinorOpacity),
                gridRatio: parseFloat(message.gridRatio),
                majorUnitFrequency: parseFloat(message.majorUnitFrequency)
              });
            } else {
              // Fallback to direct material property access
              let gm = currentRobotScene.ground.material as Materials.GridMaterial;
              // These are flipped on purpose
              gm.lineColor = BABYLON.Color3.FromHexString(message.gridMainColor);
              gm.mainColor = BABYLON.Color3.FromHexString(message.gridLineColor);
              gm.minorUnitVisibility = parseFloat(message.gridMinorOpacity);
              gm.gridRatio = parseFloat(message.gridRatio);
              gm.majorUnitFrequency = parseFloat(message.majorUnitFrequency);
            }

            // Configure mirror properties based on reflectivity setting
            const mirrorReflectivity = parseFloat(message.mirrorReflectivity) || 0;
            
            if (typeof robotSceneAny.setMirrorProperties === 'function') {
              if (mirrorReflectivity > 0) {
                // Create toned-down color from grid main color
                const gridMainColor = BABYLON.Color3.FromHexString(message.gridMainColor);
                const tonedDownColor = gridMainColor.scale(0.3); // Reduce intensity by 70%
                const tintColorHex = tonedDownColor.toHexString();
                
                vscode?.postMessage({
                  command: "trace",
                  text: `Setting mirror properties: reflectivity=${mirrorReflectivity}, tintColor=${tintColorHex}`,
                });
                
                robotSceneAny.setMirrorProperties({
                  reflectionLevel: 0.3,
                  alpha: 0.4,
                  tintColor: tintColorHex,
                  blurKernel: 16,
                  roughness: 0.6,
                  enabled: true
                });
              } else {
                // Disable mirror when reflectivity is 0
                vscode?.postMessage({
                  command: "trace",
                  text: "Disabling mirror (reflectivity is 0)",
                });
                
                robotSceneAny.setMirrorProperties({
                  enabled: false
                });
              }
            } else {
              // API not available yet
              if (mirrorReflectivity > 0) {
                vscode?.postMessage({
                  command: "trace",
                  text: `Mirror reflectivity setting (${mirrorReflectivity}) received but setMirrorProperties API not available in RobotScene yet`,
                });
              }
            }

            if (message.debugUI) {
              currentRobotScene.scene.debugLayer.show();
            } else {
              currentRobotScene.scene.debugLayer.hide();
            }

            currentRobotScene.readyToRender = true;
          }
          break;

          case 'takeScreenshot':
            if (currentRobotScene.camera && currentRobotScene.scene) {
              const width = message.width || 1024;
              const height = message.height || 1024;

              currentRobotScene.takeScreenshot(width, height).then((base64Image) => {
                vscode?.postMessage({
                  command: "screenshotResult",
                  base64Image: base64Image,
                  width: width,
                  height: height,
                  success: true,
                });
              }).catch((error) => {
                vscode?.postMessage({
                  command: "screenshotResult",
                  width: width,
                  height: height,
                  success: false,
                  text: `Failed to take screenshot: ${error instanceof Error ? error.message : String(error)}`,
                });
              });
            }
            break;
    }
  });

  vscode?.postMessage({
    command: "ready"
  });

  const xrHelper = await currentRobotScene.scene.createDefaultXRExperienceAsync();
  
  // Create and setup the view gizmo
  if (currentRobotScene.scene && currentRobotScene.camera) {
    const viewGizmo = new ViewGizmo(currentRobotScene.scene, currentRobotScene.camera);
    viewGizmo.create();
  }
}

/**
 * ViewGizmo - A 3D orientation cube that shows current camera orientation
 * and allows clicking faces to snap camera to standard views
 */
class ViewGizmo {
  private mainScene: BABYLON.Scene;
  private mainCamera: BABYLON.ArcRotateCamera;
  private gizmoScene: BABYLON.Scene;
  private gizmoCamera: BABYLON.ArcRotateCamera;
  private gizmoCube: BABYLON.Mesh | null = null;
  private gizmoCanvas: HTMLCanvasElement;
  private gizmoEngine: BABYLON.Engine;
  private faceData: Map<BABYLON.AbstractMesh, number> = new Map();
  
  constructor(mainScene: BABYLON.Scene, mainCamera: BABYLON.ArcRotateCamera) {
    this.mainScene = mainScene;
    this.mainCamera = mainCamera;
    
    // Create overlay canvas for gizmo - smaller and positioned in corner
    const container = document.createElement('div');
    container.id = 'gizmoContainer';
    container.style.position = 'fixed';
    container.style.bottom = '20px';
    container.style.right = '20px';
    container.style.width = '140px';
    container.style.height = '140px';
    container.style.zIndex = '10000';
    container.style.pointerEvents = 'auto';
    document.body.appendChild(container);
    
    this.gizmoCanvas = document.createElement('canvas');
    this.gizmoCanvas.id = 'gizmoCanvas';
    this.gizmoCanvas.width = 140;
    this.gizmoCanvas.height = 140;
    this.gizmoCanvas.style.borderRadius = '8px';
    this.gizmoCanvas.style.border = '2px solid #666';
    this.gizmoCanvas.style.cursor = 'grab';
    this.gizmoCanvas.style.display = 'block';
    this.gizmoCanvas.style.pointerEvents = 'auto';
    container.appendChild(this.gizmoCanvas);
    
    // Create separate engine/scene for gizmo
    this.gizmoEngine = new BABYLON.Engine(this.gizmoCanvas, true);
    this.gizmoScene = new BABYLON.Scene(this.gizmoEngine);
    this.gizmoScene.clearColor = new BABYLON.Color4(0.15, 0.15, 0.15, 1);
    
    // Create camera for gizmo scene
    this.gizmoCamera = new BABYLON.ArcRotateCamera(
      'gizmoCamera',
      0, 
      Math.PI / 2.5,
      2.5,
      BABYLON.Vector3.Zero(),
      this.gizmoScene
    );
    this.gizmoCamera.attachControl(this.gizmoCanvas, true);
    this.gizmoCamera.inputs.clear();
  }
  
  create(): void {
    // Add light to gizmo scene
    const light = new BABYLON.HemisphericLight('light', new BABYLON.Vector3(1, 1, 1), this.gizmoScene);
    light.intensity = 1.5;
    
    // Create parent mesh for the cube
    this.gizmoCube = new BABYLON.Mesh('gizmoCube', this.gizmoScene);
    
    // Define faces with colors matching standard axis colors
    const faces = [
      { name: 'Front', pos: [0, 0, 0.5], axis: 'Z+', color: new BABYLON.Color3(0, 0, 1), faceId: 0 },
      { name: 'Back', pos: [0, 0, -0.5], axis: 'Z-', color: new BABYLON.Color3(0, 0, 0.6), faceId: 1 },
      { name: 'Right', pos: [0.5, 0, 0], axis: 'X+', color: new BABYLON.Color3(1, 0, 0), faceId: 2 },
      { name: 'Left', pos: [-0.5, 0, 0], axis: 'X-', color: new BABYLON.Color3(0.6, 0, 0), faceId: 3 },
      { name: 'Top', pos: [0, 0.5, 0], axis: 'Y+', color: new BABYLON.Color3(0, 1, 0), faceId: 4 },
      { name: 'Bottom', pos: [0, -0.5, 0], axis: 'Y-', color: new BABYLON.Color3(0, 0.6, 0), faceId: 5 }
    ];
    
    // Create each face as a plane
    faces.forEach(face => {
      // Create plane for face
      const plane = BABYLON.MeshBuilder.CreatePlane(`${face.name}_plane`, { size: 0.9 }, this.gizmoScene);
      plane.parent = this.gizmoCube;
      plane.position = new BABYLON.Vector3(face.pos[0], face.pos[1], face.pos[2]);
      
      // Rotate plane to face outward
      if (face.name === 'Back') plane.rotation.y = Math.PI;
      else if (face.name === 'Right') plane.rotation.y = -Math.PI / 2;
      else if (face.name === 'Left') plane.rotation.y = Math.PI / 2;
      else if (face.name === 'Top') plane.rotation.x = Math.PI / 2;
      else if (face.name === 'Bottom') plane.rotation.x = -Math.PI / 2;
      
      // Create material with texture
      const mat = new BABYLON.StandardMaterial(`mat_${face.name}`, this.gizmoScene);
      mat.diffuseColor = face.color;
      mat.specularColor = new BABYLON.Color3(0.2, 0.2, 0.2);
      
      // Create dynamic texture with text
      const texture = new BABYLON.DynamicTexture(`tex_${face.name}`, 256, this.gizmoScene);
      const ctx = texture.getContext() as CanvasRenderingContext2D;
      
      // Draw colored background
      ctx.fillStyle = face.color.toHexString();
      ctx.fillRect(0, 0, 256, 256);
      
      // Draw text
      ctx.fillStyle = '#FFFFFF';
      ctx.shadowColor = '#000000';
      ctx.shadowBlur = 4;
      ctx.shadowOffsetX = 2;
      ctx.shadowOffsetY = 2;
      
      ctx.font = 'bold 32px Arial';
      (ctx as any).textAlign = 'center';
      (ctx as any).textBaseline = 'middle';
      ctx.fillText(face.name, 128, 90);
      
      ctx.font = 'bold 24px Arial';
      ctx.fillText(`(${face.axis})`, 128, 150);
      
      texture.update();
      
      // Assign texture and material
      mat.emissiveTexture = texture;
      plane.material = mat;
      
      // Store face ID for picking
      this.faceData.set(plane, face.faceId);
    });
    
    // Setup click handler
    this.setupClickHandler();
    
    // Render loop
    this.gizmoEngine.runRenderLoop(() => {
      this.syncOrientation();
      this.gizmoScene.render();
    });
    
    window.addEventListener('resize', () => {
      this.gizmoEngine.resize();
    });
  }
  
  private syncOrientation(): void {
    // Sync gizmo camera with main camera
    if (this.gizmoCamera && this.mainCamera) {
      this.gizmoCamera.alpha = this.mainCamera.alpha;
      this.gizmoCamera.beta = this.mainCamera.beta;
    }
  }
  
  private setupClickHandler(): void {
    this.gizmoCanvas.addEventListener('click', (event: MouseEvent) => {
      // Use scene's built-in picking
      const pickResult = this.gizmoScene.pick(event.offsetX, event.offsetY, (mesh) => {
        return this.gizmoCube?.getChildren().includes(mesh) || false;
      });
      
      if (pickResult && pickResult.hit && pickResult.pickedMesh) {
        const faceId = this.faceData.get(pickResult.pickedMesh);
        if (faceId !== undefined) {
          this.snapToView(faceId);
        }
      }
    });
    
    // Cursor feedback
    this.gizmoCanvas.addEventListener('mousemove', (event: MouseEvent) => {
      const pickResult = this.gizmoScene.pick(event.offsetX, event.offsetY, (mesh) => {
        return this.gizmoCube?.getChildren().includes(mesh) || false;
      });
      
      this.gizmoCanvas.style.cursor = (pickResult && pickResult.hit) ? 'pointer' : 'grab';
    });
  }
  
  private snapToView(faceId: number): void {
    const views: { [key: number]: { alpha: number; beta: number } } = {
      0: { alpha: 0, beta: Math.PI / 2 },
      1: { alpha: Math.PI, beta: Math.PI / 2 },
      2: { alpha: Math.PI / 2, beta: Math.PI / 2 },
      3: { alpha: -Math.PI / 2, beta: Math.PI / 2 },
      4: { alpha: 0, beta: 0 },
      5: { alpha: 0, beta: Math.PI }
    };
    
    const target = views[faceId];
    if (!target) return;
    
    // Animate main camera
    BABYLON.Animation.CreateAndStartAnimation(
      'snapAlpha',
      this.mainCamera,
      'alpha',
      60,
      30,
      this.mainCamera.alpha,
      target.alpha,
      BABYLON.Animation.ANIMATIONLOOPMODE_CONSTANT
    );
    
    BABYLON.Animation.CreateAndStartAnimation(
      'snapBeta',
      this.mainCamera,
      'beta',
      60,
      30,
      this.mainCamera.beta,
      target.beta,
      BABYLON.Animation.ANIMATIONLOOPMODE_CONSTANT
    );
  }
}

// Just like a regular webpage we need to wait for the webview
// DOM to load before we can reference any of the HTML elements
// or toolkit components
window.addEventListener("load", main);
