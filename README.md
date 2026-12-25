# Robot Developer Extensions for URDF
This extension provides developer tooling for Unified Robot Description Format (URDF) and Xacro Editing and Preview. 

![URDF Preview](https://raw.githubusercontent.com/Ranch-Hand-Robotics/rde-urdf/refs/heads/main/docs/URDF_Preview.png)

## Features

### Core URDF/Xacro Editing
- **3D Preview**: Real-time rendering with BabylonJS engine
- **Link & Joint Visualization**: Visual representation of robot structure
- **Interactive Controls**: Camera controls, rotation gizmos, and axis visualization
- **Collision Visualization**: Toggle collision geometry display
- **Real-time Validation**: Inline error highlighting with detailed diagnostics
  - XML syntax validation with line/column precision
  - URDF structure validation (required elements and attributes)
  - Character set validation (UTF-8 compliance)
  - Geometry validation (box size, cylinder/sphere radius, mesh filename)
  - Joint type validation (revolute, continuous, prismatic, fixed, floating, planar)
  - Link reference validation (parent/child link existence checks)
  - Xacro-aware validation (recognizes properties and expressions)
- **Schema Validation**: XML schema validation for URDF and Xacro files
- **Syntax Highlighting**: Full syntax support for URDF, Xacro, and OpenSCAD
- **Xacro Arguments & Environment Variables**: Configure arguments and environment variables via `.vscode/xacro.json`

### IntelliSense & Navigation
- **Go to Definition (F12)**:
  - Jump to URDF links, joints, xacro macros, and properties
  - Navigate to OpenSCAD modules and functions across files
  - Resolve package paths and file references
  - Cross-file symbol resolution via includes
- **Enhanced Hover Documentation**:
  - URDF/Xacro elements with full XML signatures and inline attributes
  - OpenSCAD modules/functions with parameters from comments
  - Built-in element documentation with types and defaults
  - Source file location for imported definitions
- **Code Completion**:
  - URDF/Xacro element snippets with placeholders
  - OpenSCAD built-in functions and transformations
  - Xacro property reference completion (`${}`)
  - Contextual suggestions based on cursor position

### OpenSCAD Support
- **Integrated Editing**: Full OpenSCAD language support with syntax highlighting
- **Live Preview**: Automatic STL conversion and 3D rendering
- **Export Menu**: Export STL, Export SVG, or batch Export Parts from the OpenSCAD context menu, with an optional workspace-relative parts output directory
- **Real-time Validation**: Compiler-based syntax checking with inline error highlighting
  - Syntax error detection with precise line/column reporting
  - Runtime error detection from OpenSCAD compiler
  - Warning messages for potential issues
  - Debounced validation to avoid excessive compilation
- **Library Management**: Automatic discovery of libraries from workspace and system paths
- **Performance Optimizations**: Fast preview mode with configurable timeouts
- **Documentation Generation**: Extract module/function docs from comments
- **Snippets**: Common OpenSCAD patterns for quick coding

### Visual Customization
- **Color Settings**: Background, grid, and mirror customization
- **Camera Configuration**: Distance, angles, and view presets
- **Grid Properties**: Line color, spacing, opacity controls
- **Mirror Effects**: Reflective ground plane with configurable reflectivity
- **Debug UI**: Optional BabylonJS inspector for advanced debugging

### AI-Assisted Development
- **GitHub Copilot Integration**: Custom prompts for URDF/Xacro/OpenSCAD
- [AI Skills](docs/AI-Skills.md): Included skills, specialized agents, example prompts, and visual validation workflows
- **Model Context Protocol (MCP) Server**: AI visual verification tools
  - Screenshot capture of 3D previews
  - OpenSCAD validation and error checking
  - OpenSCAD library documentation access
  - Visual feedback loop for code generation
- **Vibe Coding**: AI can see rendered output and suggest improvements

### Virtual Reality
- **WebXR Preview**: Immersive VR viewing of robot models
- **Interactive Exploration**: Navigate and inspect models in VR
- [Learn more about WebXR](https://ranchhandrobotics.com/rde-urdf/WebXRPreview.html)


## Coming Soon
- [Physics Emulation](https://github.com/ranchhandrobotics/vscode_urdf/issues/4)
- [Kinematics Visualization](https://github.com/ranchhandrobotics/vscode_urdf/issues/5)
- [External URDF / Xacro References](https://github.com/ranchhandrobotics/vscode_urdf/issues/6)

## Quick Start
1. Open a URDF, .xacro, or OpenSCAD file
2. Right-click and select **"Preview"** or press `Ctrl+Shift+P` → "URDF: Preview"
3. Use **F12** (Go to Definition) on any link, joint, or module name to navigate
4. Hover over elements to see inline documentation with parameters

### Navigation Tips
- **F12** on link/joint names → Jump to definition
- **F12** on xacro macro calls → Jump to macro definition
- **F12** on OpenSCAD module calls → Jump to module (even in libraries)
- **F12** on file paths → Open the referenced file
- **Hover** on elements → See full signature with parameters and types

For detailed configuration options, see the [Configuration Guide](https://ranchhandrobotics.com/rde-urdf/Configuration.html).

### Xacro Arguments & Environment Variables Configuration
The extension supports passing arguments and environment variables to Xacro files during preview without modifying the source files. This is useful for:
- Testing different robot configurations
- Using environment-specific paths
- Configuring robot parameters for different deployments

**How it works:**
1. When you preview a Xacro file containing `<xacro:arg>` declarations or `$(env ...)` / `$(optenv ...)` references, the extension automatically detects them
2. You'll be prompted to create a `.vscode/xacro.json` configuration file
3. The configuration file maps file paths (with wildcard support) to argument and environment variable values

**Creating the configuration file:**

Create `.vscode/xacro.json` in your workspace:

```json
{
  "version": "1.0.0",
  "${workspaceFolder}/urdf/robot.xacro": {
    "args": {
      "robot_name": "my_robot",
      "base_width": "0.5",
      "wheel_count": "4"
    },
    "env": {
      "ROBOT_PREFIX": "test",
      "MESH_PATH": "/meshes"
    }
  },
  "**/*.xacro": {
    "args": {
      "default_color": "0.8 0.2 0.2 1.0"
    }
  }
}
```

**Features:**
- **Wildcard patterns**: Use `**/*.xacro` or `robot_*.xacro` to match multiple files
- **Variable substitution**: `${workspaceFolder}` resolves to your workspace root
- **Environment fallback**: If an environment variable is not in the config, the extension checks `process.env`
- **Automatic detection**: The extension detects `xacro:arg`, `$(arg ...)`, `$(env ...)`, and `$(optenv ...)` usage

**Example Xacro file:**
```xml
<?xml version="1.0"?>
<robot name="configurable_robot" xmlns:xacro="http://www.ros.org/wiki/xacro">
  <xacro:arg name="robot_name" default="default_robot"/>
  <xacro:arg name="base_size" default="0.5"/>
  
  <xacro:property name="mesh_path" value="$(optenv MESH_PATH /default/meshes)"/>
  
  <link name="$(arg robot_name)_base">
    <visual>
      <geometry>
        <box size="$(arg base_size) $(arg base_size) 0.1"/>
      </geometry>
    </visual>
  </link>
</robot>
```

### OpenSCAD Library Configuration
The extension automatically loads OpenSCAD libraries from:
- **SCAD file directory**: The directory containing the SCAD file (highest priority). Only this directory and its subdirectories are loaded from the workspace.
- **OS-specific default paths**:
  - **Windows**: `%USERPROFILE%\Documents\OpenSCAD\libraries`
  - **Linux**: `$HOME/.local/share/OpenSCAD/libraries` 
  - **macOS**: `$HOME/Documents/OpenSCAD/libraries`

**Performance Note**: The workspace root is no longer automatically included to avoid copying large directories like `.git`, `node_modules`, or virtual environments. Files in the same directory as the SCAD file can still reference each other.

To add additional custom library paths:
1. Open VS Code settings (`Ctrl+,`)
2. Search for "urdf-editor.OpenSCADLibraryPaths"
3. Add additional library directories (supports `${workspaceFolder}` variable)

Example settings.json:
```json
{
  "urdf-editor.OpenSCADLibraryPaths": [
    "${workspaceFolder}/scad_libs",
    "C:\\MyLibraries\\OpenSCAD",
    "/usr/local/share/openscad/libraries"
  ]
}
```

### OpenSCAD Exported Parts Directory

By default, **Export Parts** writes generated STL and SVG files beside the source `.scad` file. To place generated parts in a separate directory, set a workspace-relative path:

```json
{
  "urdf-editor.OpenSCADPartsOutputDirectory": "${workspaceFolder}/build/openscad-parts"
}
```

`${workspaceFolder}` expands to the workspace folder containing the source file; a plain relative value such as `build/openscad-parts` works too. The directory is created automatically. Leave the setting empty to retain the default behavior. Absolute paths and paths outside the workspace are rejected. See the [OpenSCAD guide](https://ranchhandrobotics.com/rde-urdf/OpenSCAD.html#output-directory) for details.

### Package Search Paths Configuration
The extension automatically discovers ROS packages from:
1. **Workspace folders**: Current VS Code workspace directories
2. **ROS distro directory**: System-installed ROS packages (configured via `ROS2.distro` and `ROS2.pixiRoot`)
3. **User-specified search paths**: Additional directories you configure

**How it works:** The extension scans for `package.xml` files and extracts package names from the `<name>` element to build a package-to-path mapping.

To add custom package search paths:
1. Open VS Code settings (`Ctrl+,`)
2. Search for "urdf-editor.PackageSearchPaths"
3. Add additional directories to search for ROS packages

Example settings.json:
```json
{
  "urdf-editor.PackageSearchPaths": [
    "${workspaceFolder}/../other_ws/src",
    "/opt/ros/custom_distro/share",
    "/home/user/ros_packages"
  ]
}
```

**Variable Substitution:**
- `${workspaceFolder}` is replaced with your workspace root directory

**Package Precedence:**
- Workspace packages take precedence over ROS distro packages
- This allows you to override system packages with local development versions

**ROS Distro Configuration:**
The extension also supports ROS2 extension settings for automatic ROS distro discovery:
```json
{
  "ROS2.distro": "kilted",
  "ROS2.pixiRoot": "/path/to/pixi/ros/installation"
}
```

If `pixiRoot` is set, the extension uses `${pixiRoot}/share` for ROS packages. Otherwise, it defaults to `/opt/ros/${distro}/share`.


### OpenSCAD Documentation Generation
The extension can automatically generate documentation for your OpenSCAD libraries:

1. Open the command palette (`Ctrl+Shift+P`)
2. Run "URDF: Generate OpenSCAD Libraries Documentation"
3. Choose where to save the markdown file
4. The extension will scan all library paths and extract:
   - Header comments from library files
   - Module and function signatures
   - Parameter documentation
   - Usage examples

This documentation is also available to AI assistants via the Model Context Protocol (MCP) for intelligent code completion and suggestions.

### Model Context Protocol (MCP) Server
The extension includes an MCP server that provides AI assistants with powerful capabilities:

- **Screenshot Tools**: AI can capture and verify visual output of URDF/Xacro/OpenSCAD files
  - `take_screenshot`: Screenshot of currently active preview
  - `take_screenshot_by_filename`: Screenshot any file by path (opens preview if needed)
- **OpenSCAD Validation**: AI can check OpenSCAD files for compilation errors before declaring completion
  - `validate_openscad`: Validates an OpenSCAD file by attempting to compile it and returns any syntax or compilation errors
  - Supports both file paths and inline content validation
  - Returns detailed error messages and warnings
- **Library Documentation**: AI can access comprehensive OpenSCAD library information
  - `get_openscad_libraries`: Returns markdown documentation of all available libraries

The MCP server starts automatically when you open a preview and is accessible via HTTP on port 3005 (configurable).


## Support
If you encounter any issues with this extension, the following resources are provided:

### Github Issues
Bugs and feature requests are handled through [Github Issues in the Repository](https://github.com/Ranch-Hand-Robotics/rde-urdf/issues). 
If you find that you are hitting the same issue as someone else, please give a :+1: or comment on an existing issue.
Please provide as much details as possible, including an isolated reproduction of the issue or a pointer to an online repository.

### Discussions
[Github Discussions](https://github.com/orgs/Ranch-Hand-Robotics/discussions) are provided for community driven general guidance, walkthroughs, or support.

## Sponsor
If you find this extension useful, please consider [sponsoring Ranch Hand Robotics](https://github.com/sponsors/Ranch-Hand-Robotics) to help support the development of this extension and other open source projects.

## Acknowledgements
I was the maintainer of Microsoft's [Visual Studio Code ROS Extension](http://aka.ms/ros/vscode). It is no longer maintained, and I've been given permission to externalize the components. The URDF editor was built on work done in my private personal time, and not associated with Microsoft. This extension is a stand alone implementation and will be maintained moving forward.

This extension relies on the [Xacro-Parser](https://www.npmjs.com/package/xacro-parser) by [GKJohnson](https://github.com/gkjohnson) for stand alone Xacro parsing without requiring ROS.

This extension uses OpenSCAD WebAssembly runtime artifacts from [openscad-wasm](https://github.com/Ranch-Hand-Robotics/openscad-wasm) (integrated via [@ranchhandrobotics/babylon_ros](https://github.com/Ranch-Hand-Robotics/babylon_ros)) for OpenSCAD processing. **Important**: these runtime components are licensed under GPL-2.0-or-later.

The code for this extension unapologetically uses AI generated code.

## License
Some of the code in this extension is based on the [Visual Studio Code ROS Extension](http://aka.ms/ros/vscode) which is licensed under the MIT License. It also depends on Babylon ROS and Babylon Collada Loader by Polyhobbyist, both of which are MIT licensed.

**Important Licensing Note**: This extension distributes GPL-2.0-or-later OpenSCAD runtime components together with MIT-licensed extension code. This creates a mixed-license distribution model. Please see:

- [LICENSE-COMPATIBILITY.md](LICENSE-COMPATIBILITY.md) - Comprehensive licensing guide and compliance checklist
- [THIRD_PARTY_NOTICES.txt](THIRD_PARTY_NOTICES.txt) - OpenSCAD WASM attribution and full GPL-2.0 license text

When redistributing this extension, you must comply with both MIT and GPL-2.0 license requirements.

This extension is licensed under the MIT License, except where noted otherwise.

