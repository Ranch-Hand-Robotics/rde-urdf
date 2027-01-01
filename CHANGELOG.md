# Change Log

All notable changes to the "urdf-editor" extension will be documented in this file.

Check [Keep a Changelog](http://keepachangelog.com/) for recommendations on how to structure this file.

## [Unreleased]
### Fixed
- Restore Export Parts with Profile from the Explorer context menu by distinguishing selected files from customizer profile arguments.
- Restore the MCP Start and Stop commands and retry startup on the next port when a bind fails because the port is occupied.
- Show OpenSCAD compiler errors and warnings at their reported source locations instead of a generic first-line error.
- Fixed OpenSCAD validation calling a removed dependency export and URDF/Xacro validation using unsupported XML parser options.

### Added
- **Real-time URDF/Xacro Validation**: Comprehensive inline error highlighting and diagnostics
  - XML syntax validation with precise line/column error reporting
  - URDF structure validation (required elements, attributes, and naming)
  - Character set validation for UTF-8 compliance
  - Geometry validation for box, cylinder, sphere, and mesh elements
  - Joint type validation (revolute, continuous, prismatic, fixed, floating, planar)
  - Link reference validation with undefined link detection
  - Xacro-aware validation that recognizes properties, expressions, and macros
  - Real-time diagnostics as you type with error and warning severity levels
  - Problems panel integration for workspace-wide issue tracking
- **Real-time OpenSCAD Validation**: Compiler-based validation with inline diagnostics
  - Syntax error detection via OpenSCAD compiler with line/column precision
  - Runtime error detection from compilation process
  - Warning messages for potential issues
  - Debounced validation (500ms delay) to avoid excessive compilation during typing
  - Automatic library loading for accurate validation context
  - Problems panel integration with error and warning severity levels
- **Camera Positioning API**:
  - Updated to babylon_ros 0.4.0 with new `setDefaultCameraPosition()` API
  - New extension settings for camera angles: `CameraAlpha`, `CameraBeta`, and `CameraRadius`
  - Configurable default camera position for URDF/Xacro preview

### Added
- Added a workspace-relative output directory setting for exported OpenSCAD parts, including `${workspaceFolder}` expansion.

## [1.7.0] - 2026-06

### Added
- **OpenSCAD Rendering Enhancements**:
  - OpenSCAD Transparency support
  - Debug tools for improved inspection and troubleshooting
  - Text rendering support
  - Full Color rendering support

## [1.6.0] - 2026-04-10

### Added
- **OpenSCAD Customizer**:
  - New customizer panel for OpenSCAD files exposing top-level variables as interactive controls
  - Variable parsing extracts customizer parameters directly from `.scad` files
  - UI integration with variable filtering and improved input controls
  - Customizer configuration setting and automatic preview refresh on variable change
- **Relative Path Support in URDF**:
  - Fixed resolution of `$(find package_name)` idiom for relative mesh paths
  - Improved handling of relative paths in URDF/Xacro mesh references
- **GitHub Copilot Chat Integration**:
  - Migrated agent and skill registration to VS Code `chatFiles` contributions API
  - Added `urdf-fundamentals` skill with comprehensive URDF/Xacro syntax documentation
  - Removed programmatic agent registration in favor of declarative file-based configuration

### Changed
- Updated VS Code engine requirement to `^1.110.0`
- Upgraded GitHub Actions workflows to latest action versions

## [0.5.0] - 2026-02-19

### Added
- **OpenSCAD SVG Export**: 
  - New "Export SVG" command for .scad files available in context menu and command palette
  - Exports 2D OpenSCAD designs to SVG (Scalable Vector Graphics) format
  - Supports all configured OpenSCAD libraries during export
  - Progress notification with cancellation support
  - Automatic prompt to open exported SVG file
  - Uses openscad-wasm-prebuilt for conversion

### Fixed
- **Extension Activation**: Removed attempts to set unregistered VS Code configuration settings (`chat.useAgentSkills` and `github.copilot.chat.codeGeneration.useInstructionFiles`) that were causing extension activation failures with "Unable to write to Workspace Settings" errors. GitHub Copilot agents and skills now rely solely on file-based discovery from `.github/agents` and `.github/skills` directories.
- **Gizmo Usability**: Updated babylon_ros to 0.5.0 to fix narrow hit testing on rotation and arrow gizmos, making them easier to use and track

### Fixed
- **Extension Activation**: Removed attempts to set unregistered VS Code configuration settings (`chat.useAgentSkills` and `github.copilot.chat.codeGeneration.useInstructionFiles`) that were causing extension activation failures with "Unable to write to Workspace Settings" errors. GitHub Copilot agents and skills now rely solely on file-based discovery from `.github/agents` and `.github/skills` directories.

##  [1.4.0] - 2025-12-26

### Added
- **IntelliSense Features**:
  - Go to Definition (F12) support for OpenSCAD modules and functions across files
  - Go to Definition (F12) support for URDF/Xacro links, joints, macros, properties, and file paths
  - Enhanced hover documentation for OpenSCAD with signatures and parameter descriptions
  - Enhanced hover documentation for URDF/Xacro with inline XML attributes and types
  - Hover documentation for xacro property references (${property_name}) showing values and definitions
  - Property hover searches included files via `<xacro:include>` statements
  - Support for `$(find package_name)` syntax in xacro includes
  - Added hover documentation for `inertia` and `mass` elements
  - Performance optimization: skips getText() on large documents (>10,000 lines)
  - Smart comment extraction for user-defined OpenSCAD modules (filters decorative headers)
  - Cross-file symbol resolution via `include` and `use` statements
  - Package path resolution (package://) for URDF/Xacro files
- **Visual Configuration API**:
  - New `setCameraRadius()` method for programmatic camera control
  - New `setBackgroundColor()` method for scene background customization
  - New `setGridProperties()` method for grid appearance configuration
  - New `setVisualConfig()` method for bulk visual property updates
  - New `setMirrorProperties()` method for ground mirror configuration
  - Mirror reflectivity setting via `urdf-editor.MirrorReflectivity` (0 = disabled, >0 = enabled with opacity)
  - Automatic mirror color derivation from grid main color
- **Documentation Improvements**:
  - AI-assisted development workflow documentation in OpenSCAD.md
  - Expanded MCP integration details with tool descriptions
  - Performance optimization documentation (preview mode, timeout settings)
  - Visual programming paradigm explanation

### Fixed
- Definition provider regex patterns using correct word boundaries instead of line-start anchors
- URDF/Xacro definition provider now works with file patterns regardless of language ID assignment
- OpenSCAD hover provider made async to support cross-file documentation lookup
- Comment extraction now skips section headers and decorative comment lines

### Changed
- Updated webview to use new visual configuration APIs with backward compatibility
- Improved OpenSCAD documentation extraction to ignore ALL CAPS headers and separator lines
- Definition providers now properly escape special regex characters in symbol names
- Enhanced URDF/Xacro hover with full XML signatures showing all attributes inline

## [1.3.1] - 2025-11-21

### Added
- 'scad' keyword tag for better discoverability

### Changed
- Updated version to 1.3.1

## [1.3.0] - 2025-09-18

### Added
- Additional search paths for ROS packages via `urdf-editor.PackageSearchPaths` setting
- Test cases for peer package references
- Xacro snippet for initializing robot templates
- Support for ROS distro and pixi root references in package resolution

### Fixed
- Missing notification messages in UI
- Package resolution with relative paths

### Changed
- Refreshed UI elements and rendering pipeline
- Updated to new BabylonJS rendering system

## [1.2.0] - 2025-08-28

### Added
- **OpenSCAD Support**: Complete OpenSCAD (.scad) file editing, preview, and conversion to URDF/STL
- OpenSCAD syntax highlighting and language configuration
- OpenSCAD snippets for common patterns
- OpenSCAD library support with configurable paths via `urdf-editor.OpenSCADLibraryPaths`
- OpenSCAD worker integration for background processing
- OpenSCAD documentation generation via `urdf-editor.generateOpenSCADDocs` command
- **Model Context Protocol (MCP) Server**: AI assistant integration with tools for screenshots and library documentation
- Screenshot capture tool for URDF/Xacro/OpenSCAD previews
- MCP server commands: `urdf-editor.startMcpServer` and `urdf-editor.stopMcpServer`
- MCP server port configuration via `urdf-editor.mcpServerPort` setting
- Example URDF models for testing
- Compliance guide for GPL-2.0 dependency (OpenSCAD)
- Support for additional 3D file formats: OBJ, GLB, GLTF
- Mirror reflectivity setting via `urdf-editor.MirrorReflectivity`
- Editor title menu integration for quick preview access

### Fixed
- AI-assisted coding error handling improvements
- OpenSCAD conversion cancellation support
- BabylonJS dependency version pinning to avoid breaking changes

### Changed
- Enhanced OpenSCAD documentation with AI-assisted development features
- Improved performance optimizations for 3D rendering
- Updated URDF instruction prompts for better AI assistance
- Refactored code structure for improved readability and maintainability
- Updated babylon_ros to @ranchhandrobotics/babylon_ros v0.1.10
- Added keywords for better marketplace discoverability: ROS, ROS 2, OpenSCAD, Xacro, MCP, WebXR

### Documentation
- Added comprehensive OpenSCAD documentation
- Added MCP integration documentation
- Updated WebXR preview documentation
- Added licensing and compliance information

## [1.1.1] - 2025-08-06

### Added
- OpenVSX marketplace release pipeline
- Preview links in documentation

### Changed
- Moved URDF_Preview documentation
- Updated package dependencies for OpenVSX compatibility

## [1.1.0] - 2025-07-05

### Fixed
- BabylonJS dependencies updated to fixed versions
- Removed unused rospack arg function

### Changed
- Updated dependencies and versions in package.json
- Documentation improvements

## [1.0.1] - 2025-06-24

### Changed
- Removed Mac and Windows specific builds from release pipeline

## [1.0.0] - 2025-05-29

### Added
- Enhanced package dependencies and error handling
- Tests for package URI conversion
- Export tracing output channel for better debugging
- Enhanced error logging in URDF processing

### Fixed
- Resource loading and error handling in URDFPreview
- Missing packages logging
- Path normalization for Windows compatibility
- Issue #38: Improved resource handling

### Changed
- Updated babylon_ros and package dependencies to latest versions

## [0.0.3] - 2025-03-23

### Added
- Documentation support pages and MkDocs configuration
- Support.md documentation file

### Changed
- Updated icon image
- Updated README.md with better documentation
- Improved package.json metadata

## [0.0.2] - 2025-03-20

### Added
- Publishing to VS Code Marketplace
- Schemas for URDF and Xacro files
- Custom instructions and prompts for GitHub Copilot
- Joint visualization improvements

### Fixed
- Syntax highlighting issues
- GitHub Copilot chat configuration

## [0.0.1] - 2025-03-19

### Added
- WebXR preview support for immersive 3D viewing
- WebXR documentation

### Fixed
- Startup issues with initial loading

## [0.0.0] - 2024-12-15

### Added
- URDF Exporter for import into Isaac Sim
- WebXR initial working implementation
- Collision visualization toggle
- Mesh preview support for STL and DAE files
- 3D custom editor for mesh files
- Workflow automation and CI/CD
- Icon for the extension
- Documentation pages with MkDocs

### Fixed
- Material rendering issues
- Standalone mode error isolation
- Parse error handling

### Changed
- Reduced code duplication in preview rendering
- Improved error handling for standalone usage

## Initial Development - 2024-09-27 to 2024-11-03

### Added
- Initial URDF Editor implementation
- Standalone package management
- End-to-end URDF preview functionality
- Context menu commands for URDF/Xacro files
- Background and grid customization settings
- Camera distance configuration
- Debug UI mode

### Infrastructure
- GitHub Actions workflows
- Release automation
- License and README documentation
