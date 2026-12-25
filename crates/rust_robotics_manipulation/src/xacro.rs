//! Makes a URDF from a xacro file, without ROS and without Python.
//!
//! Most robots are described in xacro: a URDF with macros, settings and files to
//! include, which the program of that name turns into one. This does the same:
//! macros with blocks and defaults, properties and their scopes, conditions,
//! settings from YAML, and the part of Python that expressions are written in.
//!
//! It is more lenient in two ways: a package that is not there is a failure only
//! once something of it is needed, not where it is merely named, and the robot
//! can have an argument for a name whose default comes later. And it tells more: the [`Argument`]s of a file with the values that make sense for them.
//!
//! ```no_run
//! use rust_robotics_manipulation::xacro;
//!
//! # fn main() -> Result<(), Box<dyn std::error::Error>> {
//! let arguments = [("ur_type".to_string(), "ur10e".to_string())];
//! let made = xacro::from_file("ur_description/urdf/ur.urdf.xacro", &arguments, &[])?;
//! std::fs::write("robot.urdf", made.urdf)?;
//! # Ok(())
//! # }
//! ```

mod python;
mod yaml;

use std::cell::{Cell, RefCell};
use std::collections::HashMap;
use std::fmt;
use std::path::{Path, PathBuf};
use std::rc::Rc;

use rust_robotics_core::RoboticsError;

use crate::files::{plain, Files, Packages, Source};
use python::{parse_float, parse_int, Names, Value};

/// Elements in each other, those of macros included.
const DEEPEST: usize = 400;
/// Elements in all.
const MOST: usize = 2_000_000;

/// Something that a xacro file can be asked for with `name:=value`.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Argument {
    pub name: String,
    /// What it is unless it is given; the file names it without one if it is
    /// `None`.
    pub default: Option<String>,
    /// What it was here.
    pub value: String,
    /// Values for which there are files, as far as can be seen from those that
    /// were read.
    pub choices: Vec<String>,
}

/// What came out, see [`from_file`].
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Xacro {
    pub urdf: String,
    /// In the order of the file.
    pub arguments: Vec<Argument>,
    /// All that was read.
    pub files: Vec<PathBuf>,
    /// Packages that are named but were not found; `package://NAME` stands
    /// where their folder should.
    pub missing_packages: Vec<String>,
    /// What the file itself warns of, and arguments that it does not know.
    pub warnings: Vec<String>,
}

/// Why no URDF came out.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct XacroError {
    pub what: String,
    /// The file that it was in.
    pub file: PathBuf,
    /// The macros that it was in, the innermost last.
    pub macros: Vec<String>,
    /// As far as it got.
    pub arguments: Vec<Argument>,
    /// A file that could not be read.
    pub unread: Option<PathBuf>,
    /// Packages that are named but were not found.
    pub missing_packages: Vec<String>,
}

impl fmt::Display for XacroError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}: {}", self.file.display(), self.what)?;
        if !self.macros.is_empty() {
            // The innermost say most, of which there can be hundreds.
            let some = &self.macros[self.macros.len().saturating_sub(4)..];
            write!(f, " (in the macro {})", some.join(" > "))?;
        }
        if let Some(argument) = self.to_choose() {
            write!(
                f,
                ". Set {}:=, one of {}",
                argument.name,
                argument.choices.join(", ")
            )?;
        }
        Ok(())
    }
}

impl std::error::Error for XacroError {}

impl From<Box<XacroError>> for RoboticsError {
    fn from(error: Box<XacroError>) -> Self {
        Self::InvalidParameter(error.to_string())
    }
}

impl XacroError {
    /// The argument that has to be another one, if a file is missing because of
    /// its value.
    pub fn to_choose(&self) -> Option<&Argument> {
        let wrong = |a: &&Argument| !a.choices.is_empty() && !a.choices.contains(&a.value);
        self.unread.as_ref()?;
        self.arguments.iter().find(wrong)
    }

    /// That argument, and the value most like the one that it has, for a first
    /// look at a robot.
    pub fn closest_choice(&self) -> Option<(String, String)> {
        let argument = self.to_choose()?;
        let alike = |choice: &str| {
            let pairs = choice.chars().zip(argument.value.chars());
            pairs.take_while(|(a, b)| a == b).count()
        };
        // The first of several.
        let choices = argument.choices.iter().rev();
        let best = choices.max_by_key(|choice| alike(choice))?;
        Some((argument.name.clone(), best.clone()))
    }
}

/// Makes a URDF from a file. Packages are looked for in `package_dirs`, around the
/// file, and where a ROS that is set up has them.
pub fn from_file(
    path: impl AsRef<Path>,
    arguments: &[(String, String)],
    package_dirs: &[PathBuf],
) -> Result<Xacro, Box<XacroError>> {
    let packages = Packages::new(path.as_ref(), package_dirs, Source::Disk);
    expand(None, path.as_ref(), &packages, arguments)
}

/// The same with files in memory, of which those that end in `.xacro`, `.yaml` and
/// `package.xml` need their contents.
pub fn from_files(
    files: &Files,
    path: impl AsRef<Path>,
    arguments: &[(String, String)],
) -> Result<Xacro, Box<XacroError>> {
    let packages = Packages::new(path.as_ref(), &[], Source::Files(files));
    expand(None, path.as_ref(), &packages, arguments)
}

/// What a YAML file of settings has.
#[derive(Debug, Clone, PartialEq)]
pub(crate) enum Setting {
    Text(String),
    Number(f64),
    Bool(bool),
    Map(Vec<(String, Setting)>),
    /// Lists and nothing at all.
    Other,
}

impl Setting {
    pub fn get(&self, name: &str) -> Option<&Setting> {
        let Self::Map(all) = self else { return None };
        all.iter().find(|(n, _)| n == name).map(|(_, value)| value)
    }

    pub fn number(&self) -> Option<f64> {
        match self {
            Self::Number(number) => Some(*number),
            _ => None,
        }
    }

    fn new(value: &Value) -> Self {
        match value {
            Value::Bool(value) => Self::Bool(*value),
            Value::Int(value) => Self::Number(*value as f64),
            Value::Float(value) => Self::Number(*value),
            Value::Str(text) => Self::Text(text.to_string()),
            Value::Dict(all) => {
                let each = all.iter();
                Self::Map(each.map(|(k, v)| (k.text(), Self::new(v))).collect())
            }
            _ => Self::Other,
        }
    }
}

pub(crate) fn settings(text: &str) -> Result<Setting, String> {
    struct Nothing;
    impl Names for Nothing {
        fn get(&self, _: &str) -> Outcome<Option<Value>> {
            Ok(None)
        }

        fn member(&self, _: usize, _: &str) -> Outcome<Option<Value>> {
            Ok(None)
        }

        fn call(&self, _: &str, _: &[Value]) -> Outcome<Option<Value>> {
            Ok(None)
        }
    }
    yaml::parse(text, &Nothing).map(|value| Setting::new(&value))
}

/// Takes the closest choice where the value of an argument makes no sense and it was
/// not given.
pub(crate) fn expand_closest(
    path: &Path,
    packages: &Packages,
    given: &[(String, String)],
) -> Result<Xacro, Box<XacroError>> {
    const TRIES: usize = 4;
    let mut all = given.to_vec();
    for _ in 0..TRIES {
        let error = match expand(None, path, packages, &all) {
            Err(error) => error,
            made => return made,
        };
        match error.closest_choice() {
            Some((name, value)) if all.iter().all(|(n, _)| *n != name) => all.push((name, value)),
            _ => return Err(error),
        }
    }
    expand(None, path, packages, &all)
}

/// Whether this is still to be made into a URDF. Traces of xacro in comments and
/// in the settings of simulators do no harm.
pub fn is_xacro(text: &str) -> bool {
    let Ok(xml) = roxmltree::Document::parse(text) else {
        return false;
    };
    let mut parts = xml.root_element().children().filter(|n| n.is_element());
    parts.any(|part| {
        let of_robot = part.has_tag_name("link") || part.has_tag_name("joint");
        let namespace = part.tag_name().namespace().unwrap_or_default();
        namespace.contains("xacro")
            || of_robot
                && part.descendants().any(|n| {
                    let unknown = |v: &str| v.contains("${") || v.contains("$(");
                    n.attributes().any(|a| unknown(a.value()))
                })
    })
}

/// `text` is what is in the file, if that is known.
pub(crate) fn expand(
    text: Option<&str>,
    path: &Path,
    packages: &Packages,
    arguments: &[(String, String)],
) -> Result<Xacro, Box<XacroError>> {
    let machine = Machine {
        packages,
        given: arguments,
        arguments: RefCell::default(),
        used: RefCell::default(),
        stack: RefCell::new(vec![path.to_path_buf()]),
        macros: RefCell::default(),
        read: RefCell::default(),
        unread: RefCell::default(),
        missing: RefCell::default(),
        warnings: RefCell::default(),
        spaces: RefCell::default(),
        prefixes: RefCell::default(),
        depth: Cell::new(0),
        elements: Cell::new(0),
    };
    let urdf = machine.run(text, path);
    let failed = urdf.is_err();
    let arguments = machine.with_choices(failed);
    match urdf {
        Ok(urdf) => {
            let mut warnings = machine.warnings.take();
            let used = machine.used.take();
            for (name, _) in machine.given {
                if !used.contains(name) && !arguments.iter().any(|a| a.name == *name) {
                    warnings.push(format!("the file has no argument '{name}'"));
                }
            }
            Ok(Xacro {
                urdf,
                arguments,
                files: machine.read.take(),
                missing_packages: machine.missing.take(),
                warnings,
            })
        }
        Err(what) => Err(Box::new(XacroError {
            what,
            file: machine.stack.take().pop().unwrap_or_default(),
            macros: machine.macros.take(),
            arguments,
            unread: machine.unread.take(),
            missing_packages: machine.missing.take(),
        })),
    }
}

type Outcome<T> = Result<T, String>;

#[derive(Debug, Clone, Default)]
struct Element {
    name: String,
    attributes: Vec<(String, String)>,
    children: Vec<Node>,
}

#[derive(Debug, Clone)]
enum Node {
    Element(Rc<Element>),
    Text(String),
}

impl Element {
    fn get(&self, name: &str) -> Option<&str> {
        let mut all = self.attributes.iter();
        all.find(|(n, _)| n == name).map(|(_, value)| &value[..])
    }

    fn needs(&self, name: &str) -> Outcome<&str> {
        let missing = || format!("<{}> has no attribute '{name}'", self.name);
        self.get(name).ok_or_else(missing)
    }

    fn parts(&self) -> impl Iterator<Item = &Rc<Element>> {
        self.children.iter().filter_map(|node| match node {
            Node::Element(element) => Some(element),
            Node::Text(_) => None,
        })
    }

    fn write(&self, indent: usize, out: &mut String) {
        let escaped = |text: &str| {
            text.replace('&', "&amp;")
                .replace('<', "&lt;")
                .replace('>', "&gt;")
        };
        let margin = "  ".repeat(indent);
        out.push_str(&margin);
        out.push('<');
        out.push_str(&self.name);
        for (name, value) in &self.attributes {
            let value = escaped(value).replace('"', "&quot;");
            let value = value.replace('\n', "&#10;").replace('\t', "&#9;");
            out.push_str(&format!(" {name}=\"{value}\""));
        }
        let filled = |node: &&Node| !matches!(node, Node::Text(t) if t.trim().is_empty());
        let children: Vec<_> = self.children.iter().filter(filled).collect();
        if children.is_empty() {
            out.push_str("/>\n");
            return;
        }
        out.push('>');
        // Spaces around a text can matter, those around elements do not.
        let all_text = children.iter().all(|node| matches!(node, Node::Text(_)));
        if !all_text {
            out.push('\n');
        }
        for child in children {
            match child {
                Node::Element(child) => child.write(indent + 1, out),
                Node::Text(text) if all_text => out.push_str(&escaped(text)),
                Node::Text(text) => {
                    out.push_str(&format!("{margin}  {}\n", escaped(text.trim())));
                }
            }
        }
        if !all_text {
            out.push_str(&margin);
        }
        out.push_str(&format!("</{}>\n", self.name));
    }
}

/// What a property is.
#[derive(Clone)]
enum Entry {
    /// Worked out when it is first needed.
    Text(String),
    /// Just being worked out.
    Busy,
    Value(Value),
    Block(Rc<Element>),
}

/// Properties: those of the file, or of one macro.
struct Scope {
    values: RefCell<HashMap<String, Entry>>,
    parent: Option<Rc<Scope>>,
    /// It is one of an included file with a name of its own, not of a macro.
    space: bool,
}

impl Scope {
    fn new(parent: Option<Rc<Scope>>, space: bool) -> Rc<Self> {
        Rc::new(Self {
            values: RefCell::default(),
            parent,
            space,
        })
    }

    /// From the innermost on.
    fn up(self: &Rc<Self>) -> impl Iterator<Item = Rc<Self>> {
        std::iter::successors(Some(self.clone()), |scope| scope.parent.clone())
    }

    fn holder(self: &Rc<Self>, name: &str) -> Option<Rc<Self>> {
        self.up().find(|s| s.values.borrow().contains_key(name))
    }

    fn block(self: &Rc<Self>, name: &str) -> Option<Rc<Element>> {
        let holder = self.holder(name)?;
        let values = holder.values.borrow();
        match values.get(name) {
            Some(Entry::Block(block)) => Some(block.clone()),
            _ => None,
        }
    }

    fn set(&self, name: &str, value: Entry) {
        self.values.borrow_mut().insert(name.to_string(), value);
    }

    /// A value that is known. A text can turn out to be a number.
    fn set_value(&self, name: &str, value: Value) {
        self.set(name, Entry::Value(literal(value)));
    }
}

struct Macro {
    body: Rc<Element>,
    parameters: Vec<Parameter>,
}

#[derive(Debug, Clone, PartialEq, Default)]
struct Parameter {
    /// With `*` in front for a block, and `**` for what is in it.
    name: String,
    /// Taken from the property of that name around the call.
    forward: bool,
    default: Option<String>,
}

enum Called {
    Macro(Rc<Macro>),
    Space(Rc<Macros>, Rc<Scope>),
}

#[derive(Default)]
struct Macros {
    values: RefCell<HashMap<String, Called>>,
    parent: Option<Rc<Macros>>,
}

impl Macros {
    fn get<T>(self: &Rc<Self>, name: &str, found: impl Fn(&Called) -> Option<T>) -> Option<T> {
        let mut all = std::iter::successors(Some(self.clone()), |m| m.parent.clone());
        all.find_map(|macros| macros.values.borrow().get(name).and_then(&found))
    }

    /// The macro, and where it was defined.
    fn find(
        self: &Rc<Self>,
        name: &str,
        scope: &Rc<Scope>,
    ) -> Option<(Rc<Macro>, Rc<Macros>, Rc<Scope>)> {
        let mut at = (self.clone(), scope.clone());
        let mut parts: Vec<&str> = name.split('.').collect();
        let last = parts.pop()?;
        for part in parts {
            at = at.0.get(part, |called| match called {
                Called::Space(macros, scope) => Some((macros.clone(), scope.clone())),
                Called::Macro(_) => None,
            })?;
        }
        let found = at.0.get(last, |called| match called {
            Called::Macro(found) => Some(found.clone()),
            Called::Space(..) => None,
        })?;
        Some((found, at.0, at.1))
    }
}

/// What a text stands for: a number, a truth value, or itself.
fn literal(value: Value) -> Value {
    let Value::Str(text) = &value else {
        return value;
    };
    let inner = text.strip_prefix('\'').and_then(|t| t.strip_suffix('\''));
    if let Some(inner) = inner {
        return inner.into();
    }
    if text.contains('_') {
        return value;
    }
    if let Some(number) = parse_int(text) {
        return Value::Int(number);
    }
    if let Some(number) = parse_float(text) {
        return Value::Float(number);
    }
    match &text[..] {
        "true" | "True" => Value::Bool(true),
        "false" | "False" => Value::Bool(false),
        _ => value,
    }
}

/// Whether a condition holds.
fn holds(value: &Value, condition: &str) -> Outcome<bool> {
    let Value::Str(text) = value else {
        return Ok(value.is_true());
    };
    match &text[..] {
        "true" | "True" => Ok(true),
        "false" | "False" => Ok(false),
        text => match parse_float(text) {
            Some(number) => Ok(number != 0.0),
            None => Err(format!(
                "the condition \"{condition}\" is '{text}', which is neither true nor false"
            )),
        },
    }
}

/// The parameters of a macro: `a b:=1 c:='x y' d:=^ e:=^|2 *block **blocks`.
fn parameters(text: &str) -> Vec<Parameter> {
    let mut all = Vec::new();
    let mut rest = text.trim_start();
    while !rest.is_empty() {
        let end = rest.find(|c: char| c.is_whitespace() || c == ':' || c == '=');
        let end = end.filter(|&end| end > 0).unwrap_or(rest.len());
        let (name, after) = rest.split_at(end);
        let mut parameter = Parameter {
            name: name.to_string(),
            ..Default::default()
        };
        let sign = after.trim_start();
        let sign = sign.strip_prefix(":=").or_else(|| sign.strip_prefix('='));
        if let Some(after) = sign {
            let mut value = after.trim_start();
            if let Some(after) = value.strip_prefix('^') {
                parameter.forward = true;
                value = after.strip_prefix('|').unwrap_or(after);
            }
            let end = default_end(value);
            parameter.default = Some(&value[..end])
                .filter(|v| !v.is_empty())
                .map(str::to_string);
            rest = &value[end..];
        } else {
            // Whatever is stuck to it belongs to the name.
            let end = after.find(char::is_whitespace).unwrap_or(after.len());
            parameter.name.push_str(&after[..end]);
            rest = &after[end..];
        }
        all.push(parameter);
        rest = rest.trim_start();
    }
    all
}

/// Where a default ends: at a space that is in no quotes and in no expression.
fn default_end(text: &str) -> usize {
    for (start, end) in [("${", '}'), ("$(", ')')] {
        if text.starts_with(start) {
            let ends = text.match_indices(end).map(|(at, _)| at + 1);
            let mut ends = ends.filter(|&at| {
                let next = text[at..].chars().next();
                next.map_or(true, char::is_whitespace)
            });
            if let Some(end) = ends.next() {
                return end;
            }
        }
    }
    let mut quote = None;
    for (at, c) in text.char_indices() {
        match quote {
            Some(open) => {
                if c == open {
                    quote = None;
                }
            }
            None if c.is_whitespace() => return at,
            None if (c == '\'' || c == '"') && text[at + 1..].contains(c) => quote = Some(c),
            None => {}
        }
    }
    text.len()
}

/// A part of a text.
#[derive(Debug, PartialEq)]
enum Part<'a> {
    /// `${...}`
    Expression(&'a str),
    /// `$(...)`
    Command(&'a str),
    Text(&'a str),
}

fn split(text: &str) -> Outcome<Vec<Part<'_>>> {
    let mut parts = Vec::new();
    let mut rest = text;
    while !rest.is_empty() {
        let dollars = rest.len() - rest.trim_start_matches('$').len();
        if dollars == 0 {
            let end = rest.find('$').unwrap_or(rest.len());
            parts.push(Part::Text(&rest[..end]));
            rest = &rest[end..];
            continue;
        }
        let after = &rest[dollars..];
        let open = after.chars().next().filter(|c| "{(".contains(*c));
        match (open, dollars) {
            (Some(open), 1) => {
                let close = if open == '{' { '}' } else { ')' };
                let end = after.find(close);
                let end = end.ok_or_else(|| format!("a '{close}' is missing in \"{text}\""))?;
                let inside = &after[1..end];
                parts.push(match open {
                    '{' => Part::Expression(inside),
                    _ => Part::Command(inside),
                });
                rest = &after[end + 1..];
            }
            (Some(_), _) => {
                // One of them only says that this is no expression.
                parts.push(Part::Text(&rest[1..dollars + 1]));
                rest = &after[1..];
            }
            (None, _) => {
                let end = after.find('$').unwrap_or(after.len());
                parts.push(Part::Text(&rest[..dollars + end]));
                rest = &after[end..];
            }
        }
    }
    Ok(parts)
}

struct Machine<'a> {
    packages: &'a Packages<'a>,
    given: &'a [(String, String)],
    arguments: RefCell<Vec<Argument>>,
    /// Names of arguments that were asked for.
    used: RefCell<Vec<String>>,
    /// The files that it is in.
    stack: RefCell<Vec<PathBuf>>,
    /// The macros that it is in.
    macros: RefCell<Vec<String>>,
    read: RefCell<Vec<PathBuf>>,
    unread: RefCell<Option<PathBuf>>,
    missing: RefCell<Vec<String>>,
    warnings: RefCell<Vec<String>>,
    spaces: RefCell<Vec<Rc<Scope>>>,
    /// XML namespaces: `xmlns:...` and what it is.
    prefixes: RefCell<Vec<(String, String)>>,
    depth: Cell<usize>,
    elements: Cell<usize>,
}

/// The names that are known in a scope.
struct Here<'a> {
    machine: &'a Machine<'a>,
    scope: &'a Rc<Scope>,
}

impl Names for Here<'_> {
    fn get(&self, name: &str) -> Outcome<Option<Value>> {
        self.machine.lookup(name, self.scope)
    }

    fn member(&self, space: usize, name: &str) -> Outcome<Option<Value>> {
        let space = self.machine.spaces.borrow()[space].clone();
        self.machine.lookup(name, &space)
    }

    fn call(&self, name: &str, arguments: &[Value]) -> Outcome<Option<Value>> {
        let machine = self.machine;
        let said = || {
            let words: Vec<_> = arguments.iter().map(Value::text).collect();
            words.join(" ")
        };
        let first = || {
            let first = arguments.first().map(Value::text);
            first.ok_or_else(|| format!("{name}() needs an argument"))
        };
        Ok(Some(match name {
            "load_yaml" => {
                let path = machine.beside(&first()?);
                let text = machine.text(&path)?;
                machine.stack.borrow_mut().push(path);
                let value = yaml::parse(&text, self)?;
                machine.stack.borrow_mut().pop();
                value
            }
            "abs_filename" => {
                let path = machine.beside(&first()?);
                path.to_string_lossy().into_owned().into()
            }
            "dotify" => match arguments {
                [one] => one.clone(),
                _ => return Err("dotify() needs one argument".into()),
            },
            "arg" => machine.argument(&first()?)?.into(),
            "message" | "print_location" => "".into(),
            "warning" | "error" => {
                let (said, mut all) = (said(), machine.warnings.borrow_mut());
                if !all.contains(&said) {
                    all.push(said);
                }
                "".into()
            }
            "fatal" => return Err(said()),
            "tokenize" => {
                let text = first()?;
                let marks = arguments.get(1).map_or(",; ".into(), Value::text);
                let parts = text.split(|c| marks.contains(c));
                let keep = arguments.get(2).is_some_and(|skip| !skip.is_true());
                let parts = parts.filter(|part| keep || !part.is_empty());
                Value::List(Rc::new(parts.map(Value::from).collect()))
            }
            _ => return Ok(None),
        }))
    }
}

impl Machine<'_> {
    fn run(&self, text: Option<&str>, path: &Path) -> Outcome<String> {
        let root = match text {
            Some(text) => self.parse(text)?,
            None => self.parse(&self.text(path)?)?,
        };
        let scope = Scope::new(None, false);
        let mut made = Element {
            name: root.name.clone(),
            ..Default::default()
        };
        // The name of the robot is often an argument, whose default comes only
        // after it.
        let early = self.attributes(&root, &scope);
        made.attributes = early.clone().unwrap_or_default();
        self.children(&root, &mut made, &Rc::default(), &scope)?;
        if early.is_err() {
            let mut late = self.attributes(&root, &scope)?;
            late.append(&mut made.attributes);
            made.attributes = late;
        }
        // Those of included files belong to all.
        for (name, value) in self.prefixes.take() {
            if made.get(&name).is_none() {
                made.attributes.push((name, value));
            }
        }
        let mut out = String::from("<?xml version=\"1.0\"?>\n");
        made.write(0, &mut out);
        Ok(out)
    }

    /// The arguments with the values that they could have as well: those for
    /// which there are the same files.
    fn with_choices(&self, failed: bool) -> Vec<Argument> {
        let mut arguments = self.arguments.take();
        let source = self.packages.source;
        let unread = self.unread.borrow().clone().filter(|_| failed);
        // Of the file itself there is only one.
        let read = self.read.borrow();
        let read = read.get(1..).unwrap_or_default();
        for argument in &mut arguments {
            let value = &argument.value;
            if value.is_empty() || value.contains('/') {
                continue;
            }
            for path in unread.iter().chain(read.iter()) {
                let parts: Vec<_> = path.components().collect();
                for (k, part) in parts.iter().enumerate() {
                    let part = part.as_os_str().to_string_lossy();
                    let Some((before, after)) = around(&part, value) else {
                        continue;
                    };
                    if k + 1 == parts.len() && before.is_empty() && after.is_empty() {
                        // It is a file and not a kind of robot.
                        continue;
                    }
                    let folder: PathBuf = parts[..k].iter().collect();
                    let names = source.names(&folder).into_iter();
                    let fits = names.filter_map(|name| {
                        let choice = name.strip_prefix(before)?.strip_suffix(after)?;
                        let mut file = folder.join(&name);
                        for part in &parts[k + 1..] {
                            let part = part.as_os_str().to_string_lossy();
                            file.push(match around(&part, value) {
                                Some((before, after)) => format!("{before}{choice}{after}"),
                                None => part.into_owned(),
                            });
                        }
                        (!choice.is_empty() && source.is_file(&file)).then(|| choice.to_string())
                    });
                    argument.choices = fits.collect();
                }
                if !argument.choices.is_empty() {
                    argument.choices.sort_by_cached_key(|c| in_order(c));
                    break;
                }
            }
        }
        arguments
    }

    /// A path as seen from the file that it is in.
    fn beside(&self, path: &str) -> PathBuf {
        if let Some((_, inner)) = path.split_once("package://") {
            let (package, rest) = inner.split_once('/').unwrap_or((inner, ""));
            let folder = self.packages.package(package);
            return folder.map_or(path.into(), |folder| folder.join(rest));
        }
        let stack = self.stack.borrow();
        let folder = stack.last().and_then(|file| file.parent());
        folder.unwrap_or(Path::new("")).join(path)
    }

    fn text(&self, path: &Path) -> Outcome<String> {
        let bytes = self.packages.source.read(path).map_err(|error| {
            *self.unread.borrow_mut() = Some(match self.packages.source {
                Source::Disk => path.to_path_buf(),
                Source::Files(_) => plain(path),
            });
            let text = path.to_string_lossy();
            let package = text.split_once("package://").map(|(_, rest)| rest);
            match (package.and_then(|p| p.split_once('/')), error) {
                (Some((package, rest)), _) => {
                    format!("the package '{package}' is needed for its '{rest}', but was not found")
                }
                (_, RoboticsError::InvalidParameter(why)) => why,
                (_, error) => error.to_string(),
            }
        })?;
        let path = match self.packages.source {
            Source::Disk => path.to_path_buf(),
            Source::Files(_) => plain(path),
        };
        let mut read = self.read.borrow_mut();
        if !read.contains(&path) {
            read.push(path);
        }
        String::from_utf8(bytes).map_err(|_| "it is not in UTF-8".to_string())
    }

    fn parse(&self, text: &str) -> Outcome<Rc<Element>> {
        let options = roxmltree::ParsingOptions {
            allow_dtd: true,
            ..Default::default()
        };
        let xml = roxmltree::Document::parse_with_options(text, options);
        let xml = xml.map_err(|e| format!("this is no XML: {e}"))?;
        let read = self.convert(xml.root_element(), text, 0)?;
        Ok(Rc::new(read))
    }

    /// With the names as they are written, prefixes included.
    fn convert(&self, node: roxmltree::Node, text: &str, depth: usize) -> Outcome<Element> {
        if depth > DEEPEST {
            return Err("too many elements in each other".into());
        }
        let name = &text[node.range().start + 1..];
        let end = name.find(|c: char| c.is_whitespace() || c == '/' || c == '>');
        let mut name = name[..end.unwrap_or(name.len())].to_string();
        let of_xacro = |uri: &str| uri.trim_end_matches('/').ends_with("wiki/xacro");
        if node.tag_name().namespace().is_some_and(of_xacro) {
            // Whatever the file calls it.
            name = format!("xacro:{}", node.tag_name().name());
        }
        for space in node.namespaces() {
            let known = |name: &str| ["xacro", "xml"].contains(&name) || of_xacro(space.uri());
            if let Some(prefix) = space.name().filter(|name| !known(name)) {
                let name = format!("xmlns:{prefix}");
                let mut all = self.prefixes.borrow_mut();
                if !all.iter().any(|(n, _)| *n == name) {
                    all.push((name, space.uri().to_string()));
                }
            }
        }
        let attributes = node.attributes().map(|a| {
            let name = text[a.range_qname()].to_string();
            (name, a.value().to_string())
        });
        let children = node.children().filter_map(|child| {
            if child.is_element() {
                let child = self.convert(child, text, depth + 1);
                return Some(child.map(|child| Node::Element(Rc::new(child))));
            }
            let text = child.text().filter(|_| child.is_text())?;
            Some(Ok(Node::Text(text.to_string())))
        });
        Ok(Element {
            name,
            attributes: attributes.collect(),
            children: children.collect::<Outcome<_>>()?,
        })
    }

    fn argument(&self, name: &str) -> Outcome<String> {
        self.used.borrow_mut().push(name.to_string());
        let given = self.given.iter().rev().find(|(n, _)| n == name);
        if let Some((_, value)) = given {
            return Ok(value.clone());
        }
        let mut arguments = self.arguments.borrow_mut();
        if let Some(known) = arguments.iter().find(|a| a.name == name) {
            if known.default.is_some() {
                return Ok(known.value.clone());
            }
        } else {
            arguments.push(Argument {
                name: name.to_string(),
                ..Default::default()
            });
        }
        Err(format!(
            "the argument '{name}' has to be set: {name}:=VALUE"
        ))
    }

    /// `$(...)`
    fn command(&self, text: &str) -> Outcome<Value> {
        let mut words = text.split_whitespace();
        let command = words.next().unwrap_or_default();
        let words: Vec<_> = words.collect();
        let variable = |name: &str| match self.packages.source {
            Source::Disk => std::env::var(name).ok(),
            // Those of a web page say nothing.
            Source::Files(_) => None,
        };
        Ok(match (command, &words[..]) {
            ("arg", [name]) => self.argument(name)?.into(),
            ("find", [name]) => match self.packages.package(name) {
                // From the top, wherever it is written.
                Some(folder) => match self.packages.source {
                    Source::Disk => folder.to_string_lossy().into_owned().into(),
                    Source::Files(_) => format!("/{}", folder.to_string_lossy()).into(),
                },
                None => {
                    let mut missing = self.missing.borrow_mut();
                    if !missing.iter().any(|m| m == name) {
                        missing.push(name.to_string());
                    }
                    format!("package://{name}").into()
                }
            },
            ("env", [name]) => match variable(name) {
                Some(value) => value.into(),
                None => return Err(format!("the environment variable {name} is not set")),
            },
            ("optenv", [name, default @ ..]) => {
                variable(name).unwrap_or_else(|| default.join(" ")).into()
            }
            ("dirname", []) => {
                let stack = self.stack.borrow();
                let folder = stack.last().and_then(|file| file.parent());
                let folder = folder.unwrap_or(Path::new(""));
                folder.to_string_lossy().into_owned().into()
            }
            ("cwd", []) => {
                let folder = std::env::current_dir().unwrap_or_default();
                folder.to_string_lossy().into_owned().into()
            }
            ("eval", [_, ..]) => {
                let expression = text.trim_start().strip_prefix("eval").unwrap_or(text);
                python::eval(expression, &Arguments(self))?.text().into()
            }
            _ => return Err(format!("$({text}) is not known")),
        })
    }

    /// The value of a text with expressions in it. One alone keeps its kind.
    fn value(&self, text: &str, scope: &Rc<Scope>) -> Outcome<Value> {
        let mut parts = split(text)?;
        let part = |part: &Part| match part {
            Part::Text(text) => Ok((*text).into()),
            Part::Command(inside) => {
                let inside = self.value(inside, scope)?.text();
                self.command(&inside)
            }
            Part::Expression(inside) => {
                let inside = self.value(inside, scope)?.text();
                let here = Here {
                    machine: self,
                    scope,
                };
                python::eval(&inside, &here).map_err(|why| {
                    // Said once, where it went wrong.
                    match why.contains("${") {
                        true => why,
                        false => {
                            let some: String = inside.trim().chars().take(120).collect();
                            let more = if some.len() < inside.trim().len() {
                                "..."
                            } else {
                                ""
                            };
                            format!("${{{some}{more}}}: {why}")
                        }
                    }
                })
            }
        };
        if parts.len() == 1 {
            return part(&parts.remove(0));
        }
        let mut all = String::new();
        for each in &parts {
            all.push_str(&part(each)?.text());
        }
        Ok(all.into())
    }

    fn words(&self, text: &str, scope: &Rc<Scope>) -> Outcome<String> {
        match text.contains('$') {
            true => Ok(self.value(text, scope)?.text()),
            false => Ok(text.to_string()),
        }
    }

    fn lookup(&self, name: &str, scope: &Rc<Scope>) -> Outcome<Option<Value>> {
        let Some(holder) = scope.holder(name) else {
            return Ok(None);
        };
        let entry = holder.values.borrow().get(name).cloned();
        let text = match entry {
            Some(Entry::Value(value)) => return Ok(Some(value)),
            Some(Entry::Text(text)) => text,
            Some(Entry::Busy) => return Err(format!("'{name}' is defined by itself")),
            Some(Entry::Block(_)) | None => return Ok(None),
        };
        holder.set(name, Entry::Busy);
        let value = self.deeper(|| self.value(&text, &holder))?;
        let value = literal(value);
        holder.set(name, Entry::Value(value.clone()));
        Ok(Some(value))
    }

    fn deeper<T>(&self, work: impl FnOnce() -> Outcome<T>) -> Outcome<T> {
        let depth = self.depth.get();
        if depth > DEEPEST {
            return Err("too deep: does a macro call itself without an end?".into());
        }
        self.depth.set(depth + 1);
        let done = work();
        self.depth.set(depth);
        done
    }

    fn attributes(&self, of: &Element, scope: &Rc<Scope>) -> Outcome<Vec<(String, String)>> {
        let all = of.attributes.iter();
        let all = all.filter(|(name, _)| !name.starts_with("xacro:"));
        all.map(|(name, value)| Ok((name.clone(), self.words(value, scope)?)))
            .collect()
    }

    fn element(&self, of: &Element, macros: &Rc<Macros>, scope: &Rc<Scope>) -> Outcome<Element> {
        self.elements.set(self.elements.get() + 1);
        if self.elements.get() > MOST {
            return Err("this makes too many elements".into());
        }
        let mut made = Element {
            name: of.name.clone(),
            attributes: self.attributes(of, scope)?,
            children: Vec::new(),
        };
        self.children(of, &mut made, macros, scope)?;
        Ok(made)
    }

    /// Puts what the children of an element become into another one.
    fn children(
        &self,
        of: &Element,
        into: &mut Element,
        macros: &Rc<Macros>,
        scope: &Rc<Scope>,
    ) -> Outcome<()> {
        self.deeper(|| {
            for node in &of.children {
                match node {
                    Node::Text(text) => {
                        let text = self.words(text, scope)?;
                        into.children.push(Node::Text(text));
                    }
                    Node::Element(child) => self.child(child, into, macros, scope)?,
                }
            }
            Ok(())
        })
    }

    /// What is in an element, without the element itself.
    fn inside(
        &self,
        of: &Element,
        into: &mut Element,
        macros: &Rc<Macros>,
        scope: &Rc<Scope>,
    ) -> Outcome<()> {
        // Attributes set in it are not those of what is around it.
        let mut made = Element::default();
        self.children(of, &mut made, macros, scope)?;
        into.children.append(&mut made.children);
        Ok(())
    }

    fn child(
        &self,
        child: &Rc<Element>,
        into: &mut Element,
        macros: &Rc<Macros>,
        scope: &Rc<Scope>,
    ) -> Outcome<()> {
        let Some(tag) = child.name.strip_prefix("xacro:") else {
            let made = self.element(child, macros, scope)?;
            into.children.push(Node::Element(Rc::new(made)));
            return Ok(());
        };
        match tag {
            "property" => self.property(child, scope),
            "macro" => {
                let name = child.needs("name")?;
                let name = name.strip_prefix("xacro:").unwrap_or(name);
                if name == "call" || name.contains('.') {
                    return Err(format!("a macro cannot have the name '{name}'"));
                }
                let made = Macro {
                    body: child.clone(),
                    parameters: parameters(child.get("params").unwrap_or_default()),
                };
                let made = Called::Macro(Rc::new(made));
                macros.values.borrow_mut().insert(name.to_string(), made);
                Ok(())
            }
            "arg" => {
                let name = self.words(child.needs("name")?, scope)?;
                let default = child.needs("default")?;
                let given = self.given.iter().rev().find(|(n, _)| *n == name);
                let known = |a: &Argument| a.name == name && a.default.is_some();
                if self.arguments.borrow().iter().any(known) {
                    return Ok(());
                }
                // One that is given can do without a default that works.
                let default = match (self.words(default, scope), given) {
                    (Err(why), None) => return Err(why),
                    (default, _) => default.unwrap_or_default(),
                };
                let argument = Argument {
                    value: given.map_or(&default, |(_, value)| value).clone(),
                    name,
                    default: Some(default),
                    choices: Vec::new(),
                };
                let mut arguments = self.arguments.borrow_mut();
                arguments.retain(|a| a.name != argument.name);
                arguments.push(argument);
                Ok(())
            }
            "if" | "unless" => {
                let condition = child.needs("value")?;
                let value = self.value(condition, scope)?;
                if holds(&value, condition)? == (tag == "if") {
                    self.inside(child, into, macros, scope)?;
                }
                Ok(())
            }
            "insert_block" => {
                let name = child.needs("name")?;
                if let Some(block) = scope.block(&format!("**{name}")) {
                    return self.inside(&block, into, macros, scope);
                }
                let block = scope.block(&format!("*{name}"));
                let block = block.ok_or_else(|| format!("there is no block '{name}'"))?;
                let made = self.element(&block, macros, scope)?;
                into.children.push(Node::Element(Rc::new(made)));
                Ok(())
            }
            "include" => self.include(child, into, macros, scope),
            "element" => {
                let name = self.words(child.needs("xacro:name")?, scope)?;
                let made = Element {
                    name: xml_name(name)?,
                    ..(**child).clone()
                };
                self.child(&Rc::new(made), into, macros, scope)
            }
            "attribute" => {
                let name = xml_name(self.words(child.needs("name")?, scope)?)?;
                let value = self.words(child.needs("value")?, scope)?;
                match into.attributes.iter_mut().find(|(n, _)| *n == name) {
                    Some(known) => known.1 = value,
                    None => into.attributes.push((name, value)),
                }
                Ok(())
            }
            "call" => {
                let name = self.words(child.needs("macro")?, scope)?;
                let mut call = (**child).clone();
                call.attributes.retain(|(n, _)| n != "macro");
                self.call(&name, &call, into, macros, scope)
            }
            name => self.call(name, child, into, macros, scope),
        }
    }

    fn property(&self, of: &Rc<Element>, scope: &Rc<Scope>) -> Outcome<()> {
        let name = self.words(of.needs("name")?, scope)?;
        let mut letters = name.chars();
        let starts = letters
            .next()
            .is_some_and(|c| c.is_alphabetic() || c == '_');
        let valid = starts && letters.all(|c| c.is_alphanumeric() || c == '_');
        if !valid || name.starts_with("__") || python::is_reserved(&name) {
            return Err(format!("a property cannot have the name '{name}'"));
        }
        let flag = |attribute: &str, usual: bool| match of.get(attribute) {
            Some(text) => holds(&self.value(text, scope)?, text),
            None => Ok(usual),
        };
        let remove = flag("remove", false)?;
        let mut value = of.get("value");
        let default = of.get("default");
        if usize::from(value.is_some()) + usize::from(default.is_some()) + usize::from(remove) > 1 {
            return Err(format!(
                "the property '{name}' has more than one of value, default and remove"
            ));
        }
        if remove {
            for scope in scope.up() {
                scope.values.borrow_mut().remove(&name);
            }
            return Ok(());
        }
        if default.is_some() {
            if scope.holder(&name).is_some() || python::builtin(&name).is_some() {
                return Ok(());
            }
            value = default;
        }
        let mut lazy = flag("lazy_eval", true)?;
        let target = match of.get("scope") {
            Some("global") => {
                lazy = false;
                scope.up().last().unwrap_or_else(|| scope.clone())
            }
            Some("parent") => {
                lazy = false;
                // Out of a macro, to where it was called.
                let mut up = scope.up().skip(1);
                let found = match scope.space {
                    true => up.next(),
                    false => up.find(|scope| !scope.space),
                };
                match found {
                    Some(found) => found,
                    // There is nothing around it.
                    None => return Ok(()),
                }
            }
            _ => scope.clone(),
        };
        let Some(value) = value else {
            target.set(&format!("**{name}"), Entry::Block(of.clone()));
            return Ok(());
        };
        if !lazy {
            target.set_value(&name, self.value(value, scope)?);
            return Ok(());
        }
        target.set(
            &name,
            match literal(value.into()) {
                Value::Str(text) => Entry::Text(text.to_string()),
                value => Entry::Value(value),
            },
        );
        Ok(())
    }

    fn include(
        &self,
        of: &Element,
        into: &mut Element,
        macros: &Rc<Macros>,
        scope: &Rc<Scope>,
    ) -> Outcome<()> {
        let (macros, scope) = match of.get("ns") {
            Some(name) => {
                let name = self.words(name, scope)?;
                let (inner, space) = (
                    Rc::<Macros>::default(),
                    Scope::new(Some(scope.clone()), true),
                );
                let called = Called::Space(inner.clone(), space.clone());
                macros.values.borrow_mut().insert(name.clone(), called);
                let mut spaces = self.spaces.borrow_mut();
                spaces.push(space.clone());
                scope.set(&name, Entry::Value(Value::Space(spaces.len() - 1)));
                (inner, space)
            }
            None => (macros.clone(), scope.clone()),
        };
        let optional = match of.get("optional") {
            Some(text) => holds(&text.into(), text)?,
            None => false,
        };
        let path = self.beside(&self.words(of.needs("filename")?, &scope)?);
        for path in self.matching(&path) {
            let text = match self.text(&path) {
                Err(_) if optional => {
                    self.unread.take();
                    continue;
                }
                text => text?,
            };
            self.stack.borrow_mut().push(path);
            let root = self.parse(&text)?;
            self.inside(&root, into, &macros, &scope)?;
            self.stack.borrow_mut().pop();
        }
        Ok(())
    }

    /// The files that a path with `*` and `?` stands for.
    fn matching(&self, path: &Path) -> Vec<PathBuf> {
        let name = path.file_name().unwrap_or_default().to_string_lossy();
        if !name.contains(['*', '?']) {
            return vec![path.to_path_buf()];
        }
        let folder = path.parent().unwrap_or(Path::new(""));
        let names = self.packages.source.names(folder).into_iter();
        let pattern: Vec<char> = name.chars().collect();
        let fits = names.filter(|name| {
            let name: Vec<char> = name.chars().collect();
            wild(&pattern, &name)
        });
        fits.map(|name| folder.join(name)).collect()
    }

    fn call(
        &self,
        name: &str,
        call: &Element,
        into: &mut Element,
        macros: &Rc<Macros>,
        scope: &Rc<Scope>,
    ) -> Outcome<()> {
        let found = macros.find(name, scope);
        let (called, its_macros, its_scope) =
            found.ok_or_else(|| format!("there is no macro '{name}'"))?;
        self.macros.borrow_mut().push(name.to_string());
        let inner = Scope::new(Some(its_scope), false);
        let its_macros = Rc::new(Macros {
            values: RefCell::default(),
            parent: Some(its_macros),
        });
        let mut left: Vec<&Parameter> = called.parameters.iter().collect();
        for (name, value) in &call.attributes {
            let k = left.iter().position(|p| p.name == *name);
            let k = k.ok_or_else(|| format!("the macro has no parameter '{name}'"))?;
            left.remove(k);
            inner.set_value(name, self.value(value, scope)?);
        }
        // Blocks, in their order.
        let mut blocks = Element::default();
        self.children(call, &mut blocks, macros, scope)?;
        let mut parts = blocks.parts();
        for parameter in left.iter().filter(|p| p.name.starts_with('*')) {
            let block = parts.next();
            let block = block.ok_or_else(|| {
                let name = parameter.name.trim_start_matches('*');
                format!("the block '{name}' is missing")
            })?;
            inner.set(&parameter.name, Entry::Block(block.clone()));
        }
        if let Some(block) = parts.next() {
            return Err(format!("the macro has no use for <{}>", block.name));
        }
        let mut missing = Vec::new();
        for parameter in left.iter().filter(|p| !p.name.starts_with('*')) {
            let forwarded = match parameter.forward {
                true => self.lookup(&parameter.name, scope)?,
                false => None,
            };
            let value = match (forwarded, &parameter.default) {
                (Some(value), _) => value,
                (None, Some(default)) => self.value(default, scope)?,
                (None, None) => {
                    missing.push(&parameter.name[..]);
                    continue;
                }
            };
            inner.set_value(&parameter.name, value);
        }
        if !missing.is_empty() {
            return Err(format!("the macro needs {}", missing.join(", ")));
        }
        self.inside(&called.body, into, &its_macros, &inner)?;
        self.macros.borrow_mut().pop();
        Ok(())
    }
}

/// The names in `$(eval ...)`: the arguments.
struct Arguments<'a>(&'a Machine<'a>);

impl Names for Arguments<'_> {
    fn get(&self, name: &str) -> Outcome<Option<Value>> {
        let known = self.0.arguments.borrow().iter().any(|a| a.name == name)
            || self.0.given.iter().any(|(n, _)| n == name);
        Ok(match (known, name) {
            (true, _) => Some(literal(self.0.argument(name)?.into())),
            (_, "true") => Some(Value::Bool(true)),
            (_, "false") => Some(Value::Bool(false)),
            _ => None,
        })
    }

    fn member(&self, _: usize, _: &str) -> Outcome<Option<Value>> {
        Ok(None)
    }

    fn call(&self, _: &str, _: &[Value]) -> Outcome<Option<Value>> {
        Ok(None)
    }
}

fn xml_name(name: String) -> Outcome<String> {
    let mut letters = name.chars();
    let starts = letters
        .next()
        .is_some_and(|c| c.is_alphabetic() || c == '_' || c == ':');
    match starts && letters.all(|c| c.is_alphanumeric() || "_.:-".contains(c)) {
        true => Ok(name),
        false => Err(format!("'{name}' is no name in XML")),
    }
}

/// Sorts numbers in names by their size: `ur3` before `ur10`.
fn in_order(name: &str) -> Vec<(String, u64)> {
    let mut parts = Vec::new();
    let mut rest = name;
    while !rest.is_empty() {
        let digits = rest.find(|c: char| c.is_ascii_digit());
        let (word, after) = rest.split_at(digits.unwrap_or(rest.len()));
        let end = after.find(|c: char| !c.is_ascii_digit());
        let (number, after) = after.split_at(end.unwrap_or(after.len()));
        parts.push((word.to_string(), number.parse().unwrap_or(0)));
        rest = after;
    }
    parts
}

/// What is before and after `value` in a name, if it is there as a word.
fn around<'a>(name: &'a str, value: &str) -> Option<(&'a str, &'a str)> {
    let kind = |c: char| (c.is_alphabetic(), c.is_ascii_digit());
    // Between two letters or two digits, a word goes on.
    let apart = |a: Option<char>, b: Option<char>| match (a, b) {
        (Some(a), Some(b)) => !(a.is_alphanumeric() && kind(a) == kind(b)),
        _ => true,
    };
    let mut found = name.match_indices(value).map(|(at, _)| at);
    let at = found.find(|&at| {
        let (before, after) = (&name[..at], &name[at + value.len()..]);
        apart(before.chars().last(), value.chars().next())
            && apart(value.chars().last(), after.chars().next())
    })?;
    Some((&name[..at], &name[at + value.len()..]))
}

fn wild(pattern: &[char], name: &[char]) -> bool {
    match (pattern.split_first(), name.split_first()) {
        (None, None) => true,
        (Some(('*', rest)), _) => (0..=name.len()).any(|k| wild(rest, &name[k..])),
        (Some(('?', rest)), Some((_, name))) => wild(rest, name),
        (Some((a, rest)), Some((b, name))) => a == b && wild(rest, name),
        _ => false,
    }
}

#[cfg(test)]
mod tests;
