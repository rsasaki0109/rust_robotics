//! Settings in YAML, as Python reads them: that is YAML 1.1.

use std::collections::HashMap;
use std::rc::Rc;

use yaml_rust2::parser::{Event, Parser, Tag};
use yaml_rust2::scanner::TScalarStyle;

use super::python::{eval, Names, Result, Value};

const DEEPEST: usize = 64;

pub(super) fn parse(text: &str, names: &dyn Names) -> Result<Value> {
    let mut reader = Reader {
        parser: Parser::new_from_str(text),
        names,
        anchors: HashMap::new(),
        depth: 0,
    };
    loop {
        match reader.next()? {
            Event::StreamEnd => return Ok(Value::None),
            Event::StreamStart | Event::DocumentStart => {}
            other => return reader.value(other),
        }
    }
}

struct Reader<'a> {
    parser: Parser<std::str::Chars<'a>>,
    names: &'a dyn Names,
    anchors: HashMap<usize, Value>,
    depth: usize,
}

impl Reader<'_> {
    fn next(&mut self) -> Result<Event> {
        let (event, _) = self.parser.next_token().map_err(|e| e.to_string())?;
        Ok(event)
    }

    fn value(&mut self, event: Event) -> Result<Value> {
        self.depth += 1;
        if self.depth > DEEPEST {
            return Err("too many lists in each other".into());
        }
        let (value, anchor) = match event {
            Event::Scalar(text, style, anchor, tag) => {
                (self.scalar(&text, style, tag.as_ref())?, anchor)
            }
            Event::SequenceStart(anchor, _) => {
                let mut items = Vec::new();
                loop {
                    match self.next()? {
                        Event::SequenceEnd => break,
                        event => items.push(self.value(event)?),
                    }
                }
                (Value::List(Rc::new(items)), anchor)
            }
            Event::MappingStart(anchor, _) => (self.mapping()?, anchor),
            Event::Alias(anchor) => {
                let value = self.anchors.get(&anchor).cloned();
                (value.ok_or("it refers to something that is not there")?, 0)
            }
            _ => (Value::None, 0),
        };
        if anchor > 0 {
            self.anchors.insert(anchor, value.clone());
        }
        self.depth -= 1;
        Ok(value)
    }

    fn mapping(&mut self) -> Result<Value> {
        // The last one of a name counts, and those merged with `<<` only where
        // there is none.
        let mut items: Vec<(Value, Value)> = Vec::new();
        let mut merged = Vec::new();
        loop {
            let key = match self.next()? {
                Event::MappingEnd => break,
                event => self.value(event)?,
            };
            let event = self.next()?;
            let value = self.value(event)?;
            if key.text() == "<<" {
                match value {
                    Value::Dict(others) => merged.extend(others.iter().cloned()),
                    Value::List(all) => {
                        for others in all.iter() {
                            if let Value::Dict(others) = others {
                                merged.extend(others.iter().cloned());
                            }
                        }
                    }
                    _ => return Err("'<<' needs a mapping".into()),
                }
                continue;
            }
            match items.iter_mut().find(|(k, _)| k.equals(&key)) {
                Some(item) => item.1 = value,
                None => items.push((key, value)),
            }
        }
        for (key, value) in merged {
            if !items.iter().any(|(k, _)| k.equals(&key)) {
                items.push((key, value));
            }
        }
        Ok(Value::Dict(Rc::new(items)))
    }

    fn scalar(&self, text: &str, style: TScalarStyle, tag: Option<&Tag>) -> Result<Value> {
        let Some(tag) = tag else {
            return Ok(match style {
                TScalarStyle::Plain => plain(text),
                _ => text.into(),
            });
        };
        // Those of xacro.
        let unit = match &tag.suffix[..] {
            "radians" | "meters" => 1.0,
            "degrees" => std::f64::consts::PI / 180.0,
            "millimeters" => 0.001,
            "foot" => 0.3048,
            "inches" => 0.0254,
            "str" => return Ok(text.into()),
            "int" | "float" | "bool" | "null" => return Ok(plain(text)),
            other => return Err(format!("the unit '!{other}' is not known")),
        };
        let value = eval(text, &Builtin(self.names))?;
        let number = eval("float(value)", &Only(value))?;
        eval(&format!("value * {unit:?}"), &Only(number))
    }
}

/// Names of Python and the functions of xacro, without what the file defines.
struct Builtin<'a>(&'a dyn Names);

impl Names for Builtin<'_> {
    fn get(&self, _: &str) -> Result<Option<Value>> {
        Ok(None)
    }

    fn member(&self, _: usize, _: &str) -> Result<Option<Value>> {
        Ok(None)
    }

    fn call(&self, name: &str, arguments: &[Value]) -> Result<Option<Value>> {
        self.0.call(name, arguments)
    }
}

struct Only(Value);

impl Names for Only {
    fn get(&self, name: &str) -> Result<Option<Value>> {
        Ok((name == "value").then(|| self.0.clone()))
    }

    fn member(&self, _: usize, _: &str) -> Result<Option<Value>> {
        Ok(None)
    }

    fn call(&self, _: &str, _: &[Value]) -> Result<Option<Value>> {
        Ok(None)
    }
}

/// What a word without quotes is.
fn plain(text: &str) -> Value {
    match text {
        "" | "~" | "null" | "Null" | "NULL" => return Value::None,
        "true" | "True" | "TRUE" | "yes" | "Yes" | "YES" | "on" | "On" | "ON" => {
            return Value::Bool(true)
        }
        "false" | "False" | "FALSE" | "no" | "No" | "NO" | "off" | "Off" | "OFF" => {
            return Value::Bool(false)
        }
        _ => {}
    }
    let (sign, digits) = match text.as_bytes()[0] {
        b'-' => (-1, &text[1..]),
        b'+' => (1, &text[1..]),
        _ => (1, text),
    };
    match digits {
        ".inf" | ".Inf" | ".INF" => return Value::Float(f64::from(sign) * f64::INFINITY),
        ".nan" | ".NaN" | ".NAN" if digits == text => return Value::Float(f64::NAN),
        _ => {}
    }
    let numeral = digits.starts_with(|c: char| c.is_ascii_digit() || c == '.');
    if !numeral {
        return text.into();
    }
    let bare = digits.replace('_', "");
    let (base, start) = match bare.get(..2) {
        Some("0x") => (16, 2),
        Some("0b") => (2, 2),
        Some(_) if bare.starts_with('0') => (8, 1),
        _ => (10, 0),
    };
    if let Ok(value) = i64::from_str_radix(&bare[start..], base) {
        return Value::Int(i64::from(sign) * value);
    }
    // In YAML 1.1 it takes a point, and a sign in the exponent.
    let (body, power) = match bare.split_once(['e', 'E']) {
        Some((body, power)) => (body, Some(power)),
        None => (&bare[..], None),
    };
    let signed = power.map_or(true, |p| p.starts_with(['+', '-']));
    let point = body.contains('.') && body.len() > 1;
    match bare.parse::<f64>() {
        Ok(value) if point && signed => Value::Float(f64::from(sign) * value),
        _ => text.into(),
    }
}
