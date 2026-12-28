# URDF/Xacro/OpenSCAD Validation

The URDF Editor extension includes comprehensive real-time validation for URDF, Xacro, and OpenSCAD files. Errors and warnings are highlighted inline as you type, making it easier to catch and fix issues early in the development process.

## OpenSCAD Validation

### Real-time Compiler Validation
OpenSCAD files are checked using the OpenSCAD compiler's lightweight echo export, without rendering geometry. The validator:
- Runs the OpenSCAD compiler on your code
- Captures syntax errors and warnings
- Highlights the line reported by the compiler, or the column when one is available. For errors reported past the end of the file, it marks the last source character.
- Pinpoints an unmatched closing `]`, `)`, or `}` when it matches the reported error location. If it closes the wrong kind of opener, the diagnostic names the expected delimiter.
- Debounces validation (500ms delay) to avoid excessive compilation while typing

### Features

#### Syntax Error Detection
The validator shows syntax errors reported by OpenSCAD, such as:
- Missing statement terminators where a semicolon is required
- Unclosed braces or brackets
- Malformed expressions

**Example errors detected:**
```openscad
// ERROR: Malformed expression
cube(1 @ 2);

// WARNING: Undefined variables
translate([x, y, z])  // x, y, z not defined
sphere(r=5);

// ERROR: Unclosed brace
module test() {
  cube([1, 1, 1]);
// Missing closing brace
```

#### Runtime Error Detection
Catches errors that occur during OpenSCAD execution:
- Division by zero
- Invalid parameter values
- Module instantiation errors
- Include/use file not found errors

#### Warning Messages
Reports warnings for:
- Deprecated syntax or features
- Potential performance issues
- Ambiguous expressions
- Library loading messages

### Library Resolution
Live validation checks the current editor text and follows `.scad` references in `include` and `use` directives, including nested references. It searches beside the referencing file first, then checks the default OpenSCAD libraries, `urdf-editor.OpenSCADLibraryPaths`, and workspace folders. `${workspaceFolder}` expands to the workspace folder containing the file being validated.

### Using OpenSCAD Validation

**Automatic Validation:**
1. Open or create a `.scad` file
2. Validation runs automatically after you stop typing (500ms delay)
3. Errors appear as red squiggly underlines
4. Warnings appear as yellow squiggly underlines

**Viewing Errors:**
- **Inline**: Hover over underlined code to see error details
- **Problems Panel**: Press `Ctrl+Shift+M` to see all errors/warnings
- **Quick Navigation**: Click errors in Problems panel to jump to location

**Example:**
```openscad
// This shows an error because the expression is malformed
cube(1 @ 2);

// After fixing the expression, the error disappears
cube(1 + 2);
```

### Performance Considerations

**Debouncing:**
The validator waits 500ms after you stop typing before running validation. This prevents excessive compilation and keeps the editor responsive.

**Large Files:**
For complex OpenSCAD files that take time to compile, you may notice a delay before errors appear. This is normal and ensures accurate validation.

**Disabling Validation:**
If validation impacts performance, you can temporarily disable it by closing the Problems panel and ignoring inline warnings. The extension does not currently provide a setting to disable validation permanently.

## URDF/Xacro Validation

### XML Syntax Validation
The validator checks for proper XML syntax including:
- Well-formed XML structure
- Properly closed tags
- Valid attribute syntax
- Character encoding issues

**Example errors detected:**
- Unclosed tags: `<box size="1 1 1"` (missing `/>`)
- Invalid characters in tag names
- Mismatched opening/closing tags

### URDF Structure Validation

#### Required Elements
The validator ensures your URDF follows the specification:
- Root `<robot>` element must exist
- Robot must have a `name` attribute
- All links must have a `name` attribute
- All joints must have a `name` attribute

**Example:**
```xml
<!-- ERROR: Missing name attribute -->
<robot>
  <link name="base_link">...</link>
</robot>

<!-- CORRECT -->
<robot name="my_robot">
  <link name="base_link">...</link>
</robot>
```

#### Joint Validation
Validates joint definitions including:
- Joint type must be one of: `revolute`, `continuous`, `prismatic`, `fixed`, `floating`, `planar`
- Parent and child links must be defined (or be Xacro expressions)

**Example:**
```xml
<!-- ERROR: Invalid joint type -->
<joint name="my_joint" type="invalid_type">
  <parent link="base_link"/>
  <child link="end_effector"/>
</joint>

<!-- CORRECT -->
<joint name="my_joint" type="fixed">
  <parent link="base_link"/>
  <child link="end_effector"/>
</joint>
```

### Geometry Validation

#### Box Geometry
- Must have a `size` attribute
- Size must be three numbers (x y z dimensions)

**Example:**
```xml
<!-- ERROR: Wrong number of dimensions -->
<box size="1 1"/>

<!-- CORRECT -->
<box size="1 1 1"/>
```

#### Cylinder Geometry
- Must have `radius` and `length` attributes
- Both must be numeric values

**Example:**
```xml
<!-- ERROR: Missing radius -->
<cylinder length="1.0"/>

<!-- CORRECT -->
<cylinder radius="0.5" length="1.0"/>
```

#### Sphere Geometry
- Must have a `radius` attribute

**Example:**
```xml
<!-- ERROR: Missing radius -->
<sphere/>

<!-- CORRECT -->
<sphere radius="0.5"/>
```

#### Mesh Geometry
- Must have a `filename` attribute
- Filename should point to a mesh file (.stl, .dae, etc.)

**Example:**
```xml
<!-- ERROR: Missing filename -->
<mesh/>

<!-- CORRECT -->
<mesh filename="package://my_robot/meshes/base.stl"/>
```

### Link Reference Validation
The validator checks that all link references in joints point to defined links:
- Parent link must exist
- Child link must exist

**Example:**
```xml
<robot name="test">
  <link name="base_link">...</link>
  
  <!-- WARNING: undefined_link not found -->
  <joint name="test_joint" type="fixed">
    <parent link="base_link"/>
    <child link="undefined_link"/>
  </joint>
</robot>
```

### Character Set Validation
Ensures your files use valid UTF-8 encoding:
- Detects invalid control characters
- Warns about misplaced Byte Order Marks (BOM)
- Helps prevent encoding-related issues

## Xacro-Aware Validation

The validator recognizes Xacro syntax and won't flag these as errors:
- Property references: `${property_name}`
- ROS package paths: `$(find package_name)`
- Xacro expressions in attributes
- Macro-generated content

**Example:**
```xml
<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="my_robot">
  <xacro:property name="width" value="1.0"/>
  
  <!-- These Xacro expressions are recognized and validated correctly -->
  <link name="base_link">
    <visual>
      <geometry>
        <box size="${width} ${width} ${width}"/>
      </geometry>
    </visual>
  </link>
  
  <!-- Package references are also recognized -->
  <link name="mesh_link">
    <visual>
      <geometry>
        <mesh filename="package://my_robot/meshes/part.stl"/>
      </geometry>
    </visual>
  </link>
</robot>
```

## Diagnostic Severity Levels

### Errors (Red Squiggles)
Critical issues that will prevent the URDF from working:
- XML syntax errors
- Missing required attributes
- Invalid geometry specifications
- Invalid joint types
- Malformed elements

### Warnings (Yellow Squiggles)
Potential issues that may cause problems:
- Undefined link references (unless using Xacro)
- Character encoding issues
- Deprecated patterns

## Using the Validator

The validator runs automatically when you:
1. Open a `.urdf` or `.xacro` file
2. Edit the file (validation updates as you type)
3. Save the file

### Viewing Diagnostics

**Problems Panel:**
1. Open the Problems panel: `View` → `Problems` or `Ctrl+Shift+M`
2. See all validation errors and warnings across your workspace
3. Click on any problem to jump to that location in your file

**Inline Indicators:**
- Squiggly underlines appear directly in the editor
- Hover over underlined text to see the error message
- Red = Error, Yellow = Warning

**Quick Fixes:**
Many validation errors include helpful messages explaining:
- What the problem is
- What the correct format should be
- Examples of valid syntax

## Best Practices

1. **Fix errors as you type**: The real-time validation helps catch issues immediately
2. **Use the Problems panel**: See all issues across multiple files at once
3. **Check warnings**: Even if not critical, warnings can indicate potential issues
4. **Test with preview**: Use the 3D preview to verify your URDF renders correctly
5. **Validate before sharing**: Ensure your URDF has no errors before committing

## Troubleshooting

### False Positives with Xacro
If the validator flags valid Xacro expressions:
- Ensure your file includes the Xacro namespace: `xmlns:xacro="http://www.ros.org/wiki/xacro"`
- Check that property/macro names are correctly referenced
- Verify expressions use proper `${}` or `$()` syntax

### Missing Link Warnings
If you get warnings about missing links that are actually defined:
- Check for typos in link names
- Ensure the link definition appears before it's referenced
- For macro-generated links, the validator may not detect them (this is expected)

### Character Encoding Issues
If you see character encoding warnings:
- Save your file as UTF-8 encoding
- Remove any Byte Order Marks (BOM) from the file
- Check for invisible control characters

## Additional Resources

- [URDF Specification](http://wiki.ros.org/urdf)
- [Xacro Documentation](http://wiki.ros.org/xacro)
- [XML Syntax Reference](https://www.w3.org/TR/xml/)

For more help, see our [Support Guide](Support.md) or file an issue on [GitHub](https://github.com/Ranch-Hand-Robotics/rde-urdf/issues).
