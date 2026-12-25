//! The part of Python that expressions in xacro files are written in.

use std::cmp::Ordering;
use std::fmt::Write;
use std::rc::Rc;

/// Expressions in expressions, so that none can use up the stack.
const DEEPEST: usize = 64;
/// Items in a list that was not in the file.
const MOST: usize = 1_000_000;

pub(super) type Result<T> = std::result::Result<T, String>;

/// Where names have their values.
pub(super) trait Names {
    /// What the file has given this name.
    fn get(&self, name: &str) -> Result<Option<Value>>;
    /// A name in an included file that has a name itself.
    fn member(&self, space: usize, name: &str) -> Result<Option<Value>>;
    /// Calls one of the functions `xacro.name` that need more than their
    /// arguments; `None` if there is no such function.
    fn call(&self, name: &str, arguments: &[Value]) -> Result<Option<Value>>;
}

#[derive(Clone)]
pub(super) enum Value {
    None,
    Bool(bool),
    Int(i64),
    Float(f64),
    Str(Rc<str>),
    List(Rc<Vec<Value>>),
    Tuple(Rc<Vec<Value>>),
    Dict(Rc<Vec<(Value, Value)>>),
    /// A function that comes with Python or xacro, with its module.
    Function(&'static str, Rc<str>),
    /// One of a value: `text.lower`.
    Method(Rc<(Value, String)>),
    Lambda(Rc<Lambda>),
    Module(&'static str),
    /// An included file, see [`Names::member`].
    Space(usize),
}

pub(super) struct Lambda {
    parameters: Vec<String>,
    body: Expr,
    locals: Vec<(String, Value)>,
}

impl From<&str> for Value {
    fn from(text: &str) -> Self {
        Self::Str(text.into())
    }
}

impl From<String> for Value {
    fn from(text: String) -> Self {
        Self::Str(text.into())
    }
}

fn list(items: Vec<Value>) -> Value {
    Value::List(Rc::new(items))
}

fn tuple(items: Vec<Value>) -> Value {
    Value::Tuple(Rc::new(items))
}

/// As Python writes a number.
fn float(value: f64) -> String {
    if value.is_nan() {
        return "nan".into();
    }
    if value.is_infinite() {
        return if value > 0.0 { "inf" } else { "-inf" }.into();
    }
    let short = format!("{value:e}");
    let (digits, power) = short.split_once('e').unwrap_or((&short, "0"));
    let power: i32 = power.parse().unwrap_or(0);
    if value == 0.0 || (-4..16).contains(&power) {
        return format!("{value:?}");
    }
    let sign = if power < 0 { '-' } else { '+' };
    format!("{digits}e{sign}{:02}", power.abs())
}

fn quoted(text: &str) -> String {
    let quote = if text.contains('\'') && !text.contains('"') {
        '"'
    } else {
        '\''
    };
    let mut out = String::from(quote);
    for c in text.chars() {
        match c {
            '\n' => out.push_str("\\n"),
            '\t' => out.push_str("\\t"),
            '\r' => out.push_str("\\r"),
            '\\' => out.push_str("\\\\"),
            c if c == quote => {
                out.push('\\');
                out.push(c);
            }
            c => out.push(c),
        }
    }
    out.push(quote);
    out
}

impl Value {
    fn kind(&self) -> &'static str {
        match self {
            Self::None => "NoneType",
            Self::Bool(_) => "bool",
            Self::Int(_) => "int",
            Self::Float(_) => "float",
            Self::Str(_) => "str",
            Self::List(_) => "list",
            Self::Tuple(_) => "tuple",
            Self::Dict(_) => "dict",
            Self::Function(..) | Self::Method(_) | Self::Lambda(_) => "function",
            Self::Module(_) | Self::Space(_) => "namespace",
        }
    }

    /// `str(value)`
    pub fn text(&self) -> String {
        match self {
            Self::Str(text) => text.to_string(),
            other => other.repr(),
        }
    }

    fn repr(&self) -> String {
        let all = |items: &[Value]| {
            let items: Vec<_> = items.iter().map(Self::repr).collect();
            items.join(", ")
        };
        match self {
            Self::None => "None".into(),
            Self::Bool(true) => "True".into(),
            Self::Bool(false) => "False".into(),
            Self::Int(value) => value.to_string(),
            Self::Float(value) => float(*value),
            Self::Str(text) => quoted(text),
            Self::List(items) => format!("[{}]", all(items)),
            Self::Tuple(items) if items.len() == 1 => format!("({},)", all(items)),
            Self::Tuple(items) => format!("({})", all(items)),
            Self::Dict(items) => {
                let items = items.iter();
                let items: Vec<_> = items
                    .map(|(k, v)| format!("{}: {}", k.repr(), v.repr()))
                    .collect();
                format!("{{{}}}", items.join(", "))
            }
            other => format!("<{}>", other.kind()),
        }
    }

    pub fn is_true(&self) -> bool {
        match self {
            Self::None => false,
            Self::Bool(value) => *value,
            Self::Int(value) => *value != 0,
            Self::Float(value) => *value != 0.0,
            Self::Str(text) => !text.is_empty(),
            Self::List(items) | Self::Tuple(items) => !items.is_empty(),
            Self::Dict(items) => !items.is_empty(),
            _ => true,
        }
    }

    fn int(&self) -> Option<i64> {
        match self {
            Self::Bool(value) => Some(i64::from(*value)),
            Self::Int(value) => Some(*value),
            _ => None,
        }
    }

    fn number(&self) -> Option<f64> {
        match self {
            Self::Float(value) => Some(*value),
            other => other.int().map(|value| value as f64),
        }
    }

    fn needs_number(&self) -> Result<f64> {
        let kind = self.kind();
        self.number()
            .ok_or_else(|| format!("this needs a number, not the {kind} {}", self.repr()))
    }

    fn needs_int(&self) -> Result<i64> {
        self.int()
            .ok_or_else(|| format!("this needs a whole number, not {}", self.repr()))
    }

    fn needs_text(&self) -> Result<&str> {
        match self {
            Self::Str(text) => Ok(text),
            other => Err(format!("this needs a text, not {}", other.repr())),
        }
    }

    fn items(&self) -> Result<Vec<Value>> {
        match self {
            Self::List(items) | Self::Tuple(items) => Ok(items.to_vec()),
            Self::Dict(items) => Ok(items.iter().map(|(key, _)| key.clone()).collect()),
            Self::Str(text) => Ok(text.chars().map(|c| c.to_string().into()).collect()),
            other => Err(format!("a {} has no items", other.kind())),
        }
    }

    pub fn equals(&self, other: &Self) -> bool {
        match (self, other) {
            (Self::None, Self::None) => true,
            (Self::Str(a), Self::Str(b)) => a == b,
            (Self::List(a), Self::List(b)) | (Self::Tuple(a), Self::Tuple(b)) => {
                a.len() == b.len() && a.iter().zip(b.iter()).all(|(a, b)| a.equals(b))
            }
            (Self::Dict(a), Self::Dict(b)) => {
                let same = |(key, value): &(Value, Value)| {
                    get(b, key).is_some_and(|other| other.equals(value))
                };
                a.len() == b.len() && a.iter().all(same)
            }
            _ => match (self.int(), other.int()) {
                (Some(a), Some(b)) => a == b,
                _ => matches!((self.number(), other.number()), (Some(a), Some(b)) if a == b),
            },
        }
    }

    fn compare(&self, other: &Self) -> Result<Option<Ordering>> {
        Ok(match (self, other) {
            (Self::Str(a), Self::Str(b)) => Some(a.cmp(b)),
            (Self::List(a), Self::List(b)) | (Self::Tuple(a), Self::Tuple(b)) => {
                for (a, b) in a.iter().zip(b.iter()) {
                    if !a.equals(b) {
                        return a.compare(b);
                    }
                }
                Some(a.len().cmp(&b.len()))
            }
            _ => match (self.number(), other.number()) {
                (Some(a), Some(b)) => a.partial_cmp(&b),
                _ => {
                    let (a, b) = (self.repr(), other.repr());
                    return Err(format!("{a} and {b} cannot be compared by size"));
                }
            },
        })
    }

    fn has(&self, item: &Self) -> Result<bool> {
        match self {
            Self::Str(text) => Ok(text.contains(item.needs_text()?)),
            other => Ok(other.items()?.iter().any(|i| i.equals(item))),
        }
    }
}

fn get<'a>(items: &'a [(Value, Value)], key: &Value) -> Option<&'a Value> {
    let found = items.iter().find(|(k, _)| k.equals(key));
    found.map(|(_, value)| value)
}

fn put(items: &mut Vec<(Value, Value)>, key: Value, value: Value) {
    match items.iter_mut().find(|(k, _)| k.equals(&key)) {
        Some(item) => item.1 = value,
        None => items.push((key, value)),
    }
}

/// `int(text)`
pub(super) fn parse_int(text: &str) -> Option<i64> {
    text.trim().parse().ok()
}

/// `float(text)`
pub(super) fn parse_float(text: &str) -> Option<f64> {
    // Rust knows the same words for the special values, but no `1_000`.
    let text = text.trim();
    match text.contains('_') {
        true if text.starts_with(|c: char| c.is_ascii_digit()) => {
            text.replace('_', "").parse().ok()
        }
        _ => text.parse().ok(),
    }
}

#[derive(Debug, Clone, PartialEq)]
enum Token {
    Int(i64),
    Float(f64),
    Str(String),
    Name(String),
    Sign(&'static str),
}

fn tokens(text: &str) -> Result<Vec<Token>> {
    const SIGNS: [&str; 34] = [
        "**", "//", "==", "!=", "<=", ">=", "<<", ">>", "+", "-", "*", "/", "%", "<", ">", "(",
        ")", "[", "]", "{", "}", ",", ":", ".", "&", "|", "^", "~", "=", ";", "@", "!", "?", "\\",
    ];
    let bytes = text.as_bytes();
    let mut all = Vec::new();
    let mut at = 0;
    while let Some(c) = text[at..].chars().next() {
        let next = bytes.get(at + 1).copied().unwrap_or(b' ');
        if c.is_whitespace() {
            at += c.len_utf8();
        } else if c.is_ascii_digit() || c == '.' && next.is_ascii_digit() {
            let start = at;
            let hex = c == '0' && next.eq_ignore_ascii_case(&b'x');
            if hex {
                at += 2;
            }
            while let Some(&b) = bytes.get(at) {
                let power = !hex && matches!(bytes[at - usize::from(at > start)], b'e' | b'E');
                let part = b.is_ascii_alphanumeric()
                    || b == b'_'
                    || b == b'.'
                    || matches!(b, b'+' | b'-') && power;
                if !part {
                    break;
                }
                at += 1;
            }
            let digits = text[start..at].replace('_', "");
            let number = match digits.get(2..).filter(|_| hex) {
                Some(digits) => i64::from_str_radix(digits, 16).ok().map(Token::Int),
                None => (digits.parse().map(Token::Int).ok())
                    .or_else(|| digits.parse().map(Token::Float).ok()),
            };
            all.push(number.ok_or_else(|| format!("'{}' is no number", &text[start..at]))?);
        } else if c == '"' || c == '\'' {
            let triple = text[at..].starts_with(&c.to_string().repeat(3));
            let end = c.to_string().repeat(if triple { 3 } else { 1 });
            at += end.len();
            let mut inside = String::new();
            loop {
                if text[at..].starts_with(&end) {
                    at += end.len();
                    break;
                }
                let mut rest = text[at..].chars();
                let c = rest.next().ok_or("a text does not end")?;
                at += c.len_utf8();
                if c != '\\' {
                    inside.push(c);
                    continue;
                }
                let c = rest.next().ok_or("a text does not end")?;
                at += c.len_utf8();
                match c {
                    'n' => inside.push('\n'),
                    't' => inside.push('\t'),
                    'r' => inside.push('\r'),
                    '\\' | '\'' | '"' => inside.push(c),
                    '\n' => {}
                    c => inside.extend(['\\', c]),
                }
            }
            match all.last_mut() {
                // Texts next to each other are one.
                Some(Token::Str(before)) => before.push_str(&inside),
                _ => all.push(Token::Str(inside)),
            }
        } else if c.is_alphabetic() || c == '_' {
            let start = at;
            let rest = text[at..].chars();
            let name = rest.take_while(|c| c.is_alphanumeric() || *c == '_');
            at += name.map(char::len_utf8).sum::<usize>();
            // Out of reach on purpose in xacro too.
            if text[start..at].starts_with("__") {
                return Err(format!("the name '{}' is not allowed", &text[start..at]));
            }
            all.push(Token::Name(text[start..at].to_string()));
        } else {
            let sign = SIGNS.iter().find(|s| text[at..].starts_with(**s));
            let sign = sign.ok_or_else(|| format!("'{c}' has no meaning here"))?;
            at += sign.len();
            all.push(Token::Sign(sign));
        }
    }
    Ok(all)
}

#[derive(Debug, Clone)]
struct For {
    names: Vec<String>,
    of: Expr,
    conditions: Vec<Expr>,
}

#[derive(Debug, Clone)]
enum Expr {
    Int(i64),
    Float(f64),
    Str(Rc<str>),
    Name(String),
    List(Vec<Expr>),
    Tuple(Vec<Expr>),
    Dict(Vec<(Expr, Expr)>),
    Each(Box<Expr>, Vec<For>),
    EachDict(Box<(Expr, Expr)>, Vec<For>),
    Unary(&'static str, Box<Expr>),
    Binary(&'static str, Box<(Expr, Expr)>),
    /// `a < b < c`
    Compare(Box<Expr>, Vec<(&'static str, Expr)>),
    /// If, then, else
    Choice(Box<(Expr, Expr, Expr)>),
    Call(Box<Expr>, Vec<Expr>, Vec<(String, Expr)>),
    Item(Box<(Expr, Expr)>),
    Slice(Box<Expr>, [Option<Box<Expr>>; 3]),
    Member(Box<Expr>, String),
    Lambda(Vec<String>, Box<Expr>),
}

const WORDS: [&str; 9] = [
    "and", "or", "not", "in", "is", "if", "else", "for", "lambda",
];

struct Parser {
    tokens: Vec<Token>,
    at: usize,
    depth: usize,
}

impl Parser {
    fn sign(&mut self, sign: &str) -> bool {
        let is = matches!(self.tokens.get(self.at), Some(Token::Sign(s)) if *s == sign);
        self.at += usize::from(is);
        is
    }

    fn word(&mut self, word: &str) -> bool {
        let is = matches!(self.tokens.get(self.at), Some(Token::Name(n)) if n == word);
        self.at += usize::from(is);
        is
    }

    fn needs(&mut self, sign: &str) -> Result<()> {
        match self.sign(sign) {
            true => Ok(()),
            false => Err(format!("a '{sign}' is missing")),
        }
    }

    fn name(&mut self) -> Result<String> {
        match self.tokens.get(self.at) {
            Some(Token::Name(name)) if !WORDS.contains(&&name[..]) => {
                self.at += 1;
                Ok(name.clone())
            }
            _ => Err("a name is missing".into()),
        }
    }

    fn deeper<T>(&mut self, parse: impl FnOnce(&mut Self) -> Result<T>) -> Result<T> {
        if self.depth > DEEPEST {
            return Err("too many expressions in each other".into());
        }
        self.depth += 1;
        let parsed = parse(self);
        self.depth -= 1;
        parsed
    }

    fn expr(&mut self) -> Result<Expr> {
        self.deeper(|p| {
            if p.word("lambda") {
                let mut names = Vec::new();
                while !p.sign(":") {
                    names.push(p.name()?);
                    p.sign(",");
                }
                return Ok(Expr::Lambda(names, Box::new(p.expr()?)));
            }
            let then = p.level(0)?;
            if !p.word("if") {
                return Ok(then);
            }
            let condition = p.level(0)?;
            if !p.word("else") {
                return Err("an 'else' is missing".into());
            }
            Ok(Expr::Choice(Box::new((condition, then, p.expr()?))))
        })
    }

    /// From what binds least to what binds most.
    fn level(&mut self, level: usize) -> Result<Expr> {
        const LEVELS: [&[&str]; 9] = [
            &["or"],
            &["and"],
            &[], // not
            &[], // comparisons
            &["|"],
            &["^"],
            &["&"],
            &["<<", ">>"],
            &["+", "-"],
        ];
        match level {
            2 if self.word("not") => {
                let of = self.deeper(|p| p.level(2))?;
                return Ok(Expr::Unary("not", Box::new(of)));
            }
            2 => return self.level(3),
            3 => return self.comparison(),
            _ => {}
        }
        let mut left = match level {
            8 => self.product()?,
            _ => self.level(level + 1)?,
        };
        loop {
            let found = LEVELS[level].iter().find(|o| {
                if level < 2 {
                    self.word(o)
                } else {
                    self.sign(o)
                }
            });
            let Some(operator) = found else {
                return Ok(left);
            };
            let right = match level {
                8 => self.product()?,
                _ => self.level(level + 1)?,
            };
            left = Expr::Binary(operator, Box::new((left, right)));
        }
    }

    fn comparison(&mut self) -> Result<Expr> {
        let first = self.level(4)?;
        let mut others = Vec::new();
        loop {
            let signs = ["==", "!=", "<=", ">=", "<", ">"];
            let operator = if let Some(sign) = signs.into_iter().find(|s| self.sign(s)) {
                sign
            } else if self.word("in") {
                "in"
            } else if self.word("is") {
                if self.word("not") {
                    "is not"
                } else {
                    "is"
                }
            } else if self.word("not") {
                if !self.word("in") {
                    return Err("an 'in' is missing after 'not'".into());
                }
                "not in"
            } else {
                break;
            };
            others.push((operator, self.level(4)?));
        }
        Ok(match others.is_empty() {
            true => first,
            false => Expr::Compare(Box::new(first), others),
        })
    }

    fn product(&mut self) -> Result<Expr> {
        let mut left = self.unary()?;
        while let Some(operator) = ["*", "//", "/", "%"].into_iter().find(|s| self.sign(s)) {
            let right = self.unary()?;
            left = Expr::Binary(operator, Box::new((left, right)));
        }
        Ok(left)
    }

    fn unary(&mut self) -> Result<Expr> {
        if let Some(operator) = ["-", "+", "~"].into_iter().find(|s| self.sign(s)) {
            let of = self.deeper(Self::unary)?;
            return Ok(Expr::Unary(operator, Box::new(of)));
        }
        let base = self.postfix()?;
        if !self.sign("**") {
            return Ok(base);
        }
        let power = self.deeper(Self::unary)?;
        Ok(Expr::Binary("**", Box::new((base, power))))
    }

    fn postfix(&mut self) -> Result<Expr> {
        let mut value = self.atom()?;
        loop {
            if self.sign(".") {
                value = Expr::Member(Box::new(value), self.name()?);
            } else if self.sign("(") {
                let (mut arguments, mut named) = (Vec::new(), Vec::new());
                while !self.sign(")") {
                    let is_named = matches!(self.tokens.get(self.at + 1), Some(Token::Sign("=")));
                    if is_named {
                        let name = self.name()?;
                        self.needs("=")?;
                        named.push((name, self.expr()?));
                    } else {
                        let argument = self.expr()?;
                        let each = self.each()?;
                        arguments.push(match each.is_empty() {
                            true => argument,
                            false => Expr::Each(Box::new(argument), each),
                        });
                    }
                    if !self.sign(",") {
                        self.needs(")")?;
                        break;
                    }
                }
                value = Expr::Call(Box::new(value), arguments, named);
            } else if self.sign("[") {
                let mut parts = [None, None, None];
                let (mut k, mut slice) = (0, false);
                while !self.sign("]") {
                    if self.sign(":") {
                        slice = true;
                        k += 1;
                    } else if k < 3 && parts[k].is_none() {
                        parts[k] = Some(Box::new(self.items("]")?));
                    } else {
                        return Err("a ']' is missing".into());
                    }
                }
                value = match (slice, parts) {
                    (true, parts) if k < 3 => Expr::Slice(Box::new(value), parts),
                    (false, [Some(item), None, None]) => Expr::Item(Box::new((value, *item))),
                    _ => return Err("the '[]' makes no sense".into()),
                };
            } else {
                return Ok(value);
            }
        }
    }

    /// One expression, or a tuple without its brackets.
    fn items(&mut self, end: &str) -> Result<Expr> {
        let first = self.expr()?;
        if !self.sign(",") {
            return Ok(first);
        }
        let mut all = vec![first];
        let ends = |p: &Self| match p.tokens.get(p.at) {
            Some(Token::Sign(s)) => *s == end,
            other => other.is_none(),
        };
        while !ends(self) {
            all.push(self.expr()?);
            if !self.sign(",") {
                break;
            }
        }
        Ok(Expr::Tuple(all))
    }

    /// The `for ... in ... if ...` of a comprehension.
    fn each(&mut self) -> Result<Vec<For>> {
        let mut all = Vec::new();
        while self.word("for") {
            let bracket = self.sign("(");
            let mut names = vec![self.name()?];
            while self.sign(",") {
                names.push(self.name()?);
            }
            if bracket {
                self.needs(")")?;
            }
            if !self.word("in") {
                return Err("an 'in' is missing after 'for'".into());
            }
            let of = self.level(0)?;
            let mut conditions = Vec::new();
            while self.word("if") {
                conditions.push(self.level(0)?);
            }
            all.push(For {
                names,
                of,
                conditions,
            });
        }
        Ok(all)
    }

    fn atom(&mut self) -> Result<Expr> {
        let Some(token) = self.tokens.get(self.at).cloned() else {
            return Err("something is missing at the end".into());
        };
        self.at += 1;
        Ok(match token {
            Token::Int(value) => Expr::Int(value),
            Token::Float(value) => Expr::Float(value),
            Token::Str(text) => Expr::Str(text.into()),
            Token::Name(name) if WORDS.contains(&&name[..]) => {
                return Err(format!("'{name}' does not belong here"));
            }
            Token::Name(name) => Expr::Name(name),
            Token::Sign("(") => {
                if self.sign(")") {
                    return Ok(Expr::Tuple(Vec::new()));
                }
                let inside = self.items(")")?;
                let each = self.each()?;
                self.needs(")")?;
                match each.is_empty() {
                    true => inside,
                    false => Expr::Each(Box::new(inside), each),
                }
            }
            Token::Sign("[") => {
                let mut all = Vec::new();
                while !self.sign("]") {
                    all.push(self.expr()?);
                    let each = self.each()?;
                    if !each.is_empty() {
                        self.needs("]")?;
                        let of = all.pop().ok_or("nothing to repeat")?;
                        return Ok(Expr::Each(Box::new(of), each));
                    }
                    if !self.sign(",") {
                        self.needs("]")?;
                        break;
                    }
                }
                Expr::List(all)
            }
            Token::Sign("{") => {
                let mut all = Vec::new();
                while !self.sign("}") {
                    let key = self.expr()?;
                    self.needs(":")?;
                    all.push((key, self.expr()?));
                    let each = self.each()?;
                    if !each.is_empty() {
                        self.needs("}")?;
                        let of = all.pop().ok_or("nothing to repeat")?;
                        return Ok(Expr::EachDict(Box::new(of), each));
                    }
                    if !self.sign(",") {
                        self.needs("}")?;
                        break;
                    }
                }
                Expr::Dict(all)
            }
            Token::Sign(sign) => return Err(format!("'{sign}' does not belong here")),
        })
    }
}

/// Works out an expression.
pub(super) fn eval(text: &str, names: &dyn Names) -> Result<Value> {
    let mut parser = Parser {
        tokens: tokens(text)?,
        at: 0,
        depth: 0,
    };
    let expr = parser.items("")?;
    if parser.at < parser.tokens.len() {
        return Err("it goes on where it should end".into());
    }
    Eval { names }.eval(&expr, &mut Vec::new())
}

type Locals = Vec<(String, Value)>;

struct Eval<'a> {
    names: &'a dyn Names,
}

/// Names that are there without a module in front.
const PLAIN: [&str; 14] = [
    "list", "dict", "map", "len", "str", "float", "int", "bool", "min", "max", "round", "sorted",
    "range", "None",
];
const PYTHON: [&str; 9] = [
    "abs",
    "all",
    "any",
    "enumerate",
    "filter",
    "reversed",
    "sum",
    "tuple",
    "zip",
];
const XACRO: [&str; 10] = [
    "load_yaml",
    "abs_filename",
    "dotify",
    "arg",
    "message",
    "warning",
    "error",
    "fatal",
    "print_location",
    "tokenize",
];

/// Whether Python uses the word itself.
pub(super) fn is_reserved(name: &str) -> bool {
    const MORE: [&str; 26] = [
        "True", "False", "None", "as", "assert", "async", "await", "break", "class", "continue",
        "def", "del", "elif", "except", "finally", "from", "global", "import", "nonlocal", "pass",
        "raise", "return", "try", "while", "with", "yield",
    ];
    WORDS.contains(&name) || MORE.contains(&name)
}

fn constant(name: &str) -> Option<f64> {
    Some(match name {
        "pi" => std::f64::consts::PI,
        "tau" => std::f64::consts::TAU,
        "e" => std::f64::consts::E,
        "inf" => f64::INFINITY,
        "nan" => f64::NAN,
        _ => return None,
    })
}

fn function1(name: &str) -> Option<fn(f64) -> f64> {
    Some(match name {
        "sin" => f64::sin,
        "cos" => f64::cos,
        "tan" => f64::tan,
        "asin" => f64::asin,
        "acos" => f64::acos,
        "atan" => f64::atan,
        "sinh" => f64::sinh,
        "cosh" => f64::cosh,
        "tanh" => f64::tanh,
        "asinh" => f64::asinh,
        "acosh" => f64::acosh,
        "atanh" => f64::atanh,
        "sqrt" => f64::sqrt,
        "cbrt" => f64::cbrt,
        "exp" => f64::exp,
        "expm1" => f64::exp_m1,
        "log1p" => f64::ln_1p,
        "log2" => f64::log2,
        "log10" => f64::log10,
        "fabs" => f64::abs,
        "radians" => f64::to_radians,
        "degrees" => f64::to_degrees,
        "floor" => f64::floor,
        "ceil" => f64::ceil,
        "trunc" => f64::trunc,
        _ => return None,
    })
}

const MATH: [&str; 11] = [
    "atan2", "pow", "fmod", "copysign", "hypot", "log", "isnan", "isinf", "isfinite", "isclose",
    "fsum",
];

fn is_math(name: &str) -> bool {
    function1(name).is_some() || MATH.contains(&name)
}

/// What comes with Python and xacro.
pub(super) fn builtin(name: &str) -> Option<Value> {
    let function = |module| Value::Function(module, name.into());
    Some(match name {
        "True" => Value::Bool(true),
        "False" => Value::Bool(false),
        "None" => Value::None,
        "math" => Value::Module("math"),
        "python" => Value::Module("python"),
        "xacro" => Value::Module("xacro"),
        "load_yaml" | "abs_filename" | "dotify" => function("xacro"),
        _ if PLAIN.contains(&name) => function("python"),
        _ if is_math(name) => function("math"),
        _ => Value::Float(constant(name)?),
    })
}

fn member(of: &Value, name: &str, names: &dyn Names) -> Result<Value> {
    let found = match of {
        Value::Module("math") => (constant(name).map(Value::Float))
            .or_else(|| is_math(name).then(|| Value::Function("math", name.into()))),
        Value::Module("xacro") => XACRO
            .contains(&name)
            .then(|| Value::Function("xacro", name.into())),
        Value::Module(_) => match name {
            "True" | "False" => builtin(name),
            _ => (PLAIN.contains(&name) || PYTHON.contains(&name))
                .then(|| Value::Function("python", name.into())),
        },
        Value::Space(space) => names.member(*space, name)?,
        Value::Dict(items) => {
            let method = ["get", "keys", "values", "items", "copy"].contains(&name);
            match method {
                true => Some(Value::Method(Rc::new((of.clone(), name.to_string())))),
                false => get(items, &name.into()).cloned(),
            }
        }
        Value::Str(_) | Value::List(_) | Value::Tuple(_) => {
            Some(Value::Method(Rc::new((of.clone(), name.to_string()))))
        }
        _ => None,
    };
    found.ok_or_else(|| match of {
        Value::Dict(items) => missing_key(items, &name.into()),
        Value::Module(module) => format!("{module} has no '{name}' here"),
        _ => format!("there is no '{name}' in a {}", of.kind()),
    })
}

fn missing_key(items: &[(Value, Value)], key: &Value) -> String {
    let keys: Vec<_> = items.iter().take(12).map(|(k, _)| k.text()).collect();
    format!(
        "there is no key {}, only {}{}",
        key.repr(),
        keys.join(", "),
        if items.len() > 12 { ", ..." } else { "" }
    )
}

/// Where an index is in so many items.
fn place(index: &Value, length: usize) -> Result<usize> {
    let index = index.needs_int()?;
    let from_start = if index < 0 {
        index + length as i64
    } else {
        index
    };
    match usize::try_from(from_start) {
        Ok(k) if k < length => Ok(k),
        _ => Err(format!("there is no item {index}, as there are {length}")),
    }
}

fn whole(value: f64) -> Result<Value> {
    match value.is_finite() && value.abs() < 9e18 {
        true => Ok(Value::Int(value as i64)),
        false => Err(format!("{} is no whole number", float(value))),
    }
}

fn finite(value: f64, from: &[f64]) -> Result<Value> {
    match value.is_finite() || from.iter().any(|v| !v.is_finite()) {
        true => Ok(Value::Float(value)),
        false => Err("this has no value".into()),
    }
}

impl Eval<'_> {
    fn eval(&self, expr: &Expr, locals: &mut Locals) -> Result<Value> {
        let mut all = |items: &[Expr]| -> Result<Vec<Value>> {
            items.iter().map(|item| self.eval(item, locals)).collect()
        };
        Ok(match expr {
            Expr::Int(value) => Value::Int(*value),
            Expr::Float(value) => Value::Float(*value),
            Expr::Str(text) => Value::Str(text.clone()),
            Expr::Name(name) => {
                if let Some((_, value)) = locals.iter().rev().find(|(n, _)| n == name) {
                    return Ok(value.clone());
                }
                match self.names.get(name)? {
                    Some(value) => value,
                    None => builtin(name).ok_or_else(|| format!("'{name}' is not defined"))?,
                }
            }
            Expr::List(items) => list(all(items)?),
            Expr::Tuple(items) => tuple(all(items)?),
            Expr::Dict(items) => {
                let mut dict = Vec::new();
                for (key, value) in items {
                    let key = self.eval(key, locals)?;
                    put(&mut dict, key, self.eval(value, locals)?);
                }
                Value::Dict(Rc::new(dict))
            }
            Expr::Each(item, each) => {
                let mut items = Vec::new();
                self.each(each, locals, &mut |locals| {
                    items.push(self.eval(item, locals)?);
                    Ok(())
                })?;
                list(items)
            }
            Expr::EachDict(item, each) => {
                let mut dict = Vec::new();
                self.each(each, locals, &mut |locals| {
                    let key = self.eval(&item.0, locals)?;
                    put(&mut dict, key, self.eval(&item.1, locals)?);
                    Ok(())
                })?;
                Value::Dict(Rc::new(dict))
            }
            Expr::Unary(operator, of) => {
                let of = self.eval(of, locals)?;
                match (*operator, of.int()) {
                    ("not", _) => Value::Bool(!of.is_true()),
                    ("~", _) => Value::Int(!of.needs_int()?),
                    ("-", Some(value)) => Value::Int(value.checked_neg().ok_or("too large")?),
                    ("-", None) => Value::Float(-of.needs_number()?),
                    (_, Some(value)) => Value::Int(value),
                    _ => Value::Float(of.needs_number()?),
                }
            }
            Expr::Binary(operator @ ("and" | "or"), both) => {
                let left = self.eval(&both.0, locals)?;
                match left.is_true() == (*operator == "or") {
                    true => left,
                    false => self.eval(&both.1, locals)?,
                }
            }
            Expr::Binary(operator, both) => {
                let left = self.eval(&both.0, locals)?;
                binary(operator, &left, &self.eval(&both.1, locals)?)?
            }
            Expr::Compare(first, others) => {
                let mut left = self.eval(first, locals)?;
                for (operator, right) in others {
                    let right = self.eval(right, locals)?;
                    let order = || left.compare(&right);
                    let holds = match *operator {
                        "==" => left.equals(&right),
                        "!=" => !left.equals(&right),
                        "<" => order()?.is_some_and(Ordering::is_lt),
                        "<=" => order()?.is_some_and(Ordering::is_le),
                        ">" => order()?.is_some_and(Ordering::is_gt),
                        ">=" => order()?.is_some_and(Ordering::is_ge),
                        "in" => right.has(&left)?,
                        "not in" => !right.has(&left)?,
                        operator => {
                            let same = left.kind() == right.kind() && left.equals(&right);
                            same == (operator == "is")
                        }
                    };
                    if !holds {
                        return Ok(Value::Bool(false));
                    }
                    left = right;
                }
                Value::Bool(true)
            }
            Expr::Choice(parts) => match self.eval(&parts.0, locals)?.is_true() {
                true => self.eval(&parts.1, locals)?,
                false => self.eval(&parts.2, locals)?,
            },
            Expr::Call(function, arguments, named) => {
                let arguments = all(arguments)?;
                let function = self.eval(function, locals)?;
                let each = named.iter();
                let named: Result<Vec<_>> = each
                    .map(|(name, value)| Ok((name.clone(), self.eval(value, locals)?)))
                    .collect();
                self.call(&function, arguments, &named?)?
            }
            Expr::Item(both) => {
                let (of, item) = (self.eval(&both.0, locals)?, self.eval(&both.1, locals)?);
                match &of {
                    Value::Dict(items) => {
                        let found = get(items, &item).cloned();
                        found.ok_or_else(|| missing_key(items, &item))?
                    }
                    Value::Space(_) => member(&of, item.needs_text()?, self.names)?,
                    Value::Str(text) => {
                        let k = place(&item, text.chars().count())?;
                        Value::from(text.chars().skip(k).take(1).collect::<String>())
                    }
                    Value::List(items) | Value::Tuple(items) => {
                        items[place(&item, items.len())?].clone()
                    }
                    other => return Err(format!("a {} has no items", other.kind())),
                }
            }
            Expr::Slice(of, parts) => {
                let of = self.eval(of, locals)?;
                let mut part = |k: usize| match &parts[k] {
                    Some(part) => match self.eval(part, locals)? {
                        Value::None => Ok(None),
                        value => value.needs_int().map(Some),
                    },
                    None => Ok(None),
                };
                slice(&of, [part(0)?, part(1)?, part(2)?])?
            }
            Expr::Member(of, name) => member(&self.eval(of, locals)?, name, self.names)?,
            Expr::Lambda(parameters, body) => Value::Lambda(Rc::new(Lambda {
                parameters: parameters.clone(),
                body: (**body).clone(),
                locals: locals.clone(),
            })),
        })
    }

    fn each(
        &self,
        each: &[For],
        locals: &mut Locals,
        found: &mut dyn FnMut(&mut Locals) -> Result<()>,
    ) -> Result<()> {
        let Some((first, others)) = each.split_first() else {
            return found(locals);
        };
        let before = locals.len();
        for item in self.eval(&first.of, locals)?.items()? {
            match &first.names[..] {
                [name] => locals.push((name.clone(), item)),
                names => {
                    let parts = item.items()?;
                    if parts.len() != names.len() {
                        return Err(format!("{} names for {}", names.len(), item.repr()));
                    }
                    locals.extend(names.iter().cloned().zip(parts));
                }
            }
            let mut fits = true;
            for condition in &first.conditions {
                fits = fits && self.eval(condition, locals)?.is_true();
            }
            if fits {
                self.each(others, locals, found)?;
            }
            locals.truncate(before);
        }
        Ok(())
    }

    fn call(
        &self,
        function: &Value,
        arguments: Vec<Value>,
        named: &[(String, Value)],
    ) -> Result<Value> {
        let name = match function {
            Value::Lambda(lambda) => {
                if lambda.parameters.len() != arguments.len() || !named.is_empty() {
                    return Err("a lambda gets other arguments than it has".into());
                }
                let mut locals = lambda.locals.clone();
                // Each call is one more in the others, without end if it is wrong.
                if locals.len() > 1_000 {
                    return Err("too many lambdas in each other".into());
                }
                locals.extend(lambda.parameters.iter().cloned().zip(arguments));
                return self.eval(&lambda.body, &mut locals);
            }
            Value::Method(method) => return self.method(&method.0, &method.1, &arguments, named),
            Value::Function("math", name) => return math(name, &arguments),
            Value::Function("xacro", name) => {
                // Where messages go does not matter here.
                let found = self.names.call(name, &arguments)?;
                return found.ok_or_else(|| format!("{name}() is not known here"));
            }
            Value::Function(_, name) => name,
            other => return Err(format!("{} is no function", other.repr())),
        };
        let one = || match &arguments[..] {
            [one] => Ok(one),
            _ => Err(format!("{name}() needs one argument here")),
        };
        // Those that take a function have it in front.
        let mapped = |function: &Value, items: &Value| -> Result<Vec<(Value, Value)>> {
            let items = items.items()?.into_iter();
            let each = items.map(|i| Ok((self.call(function, vec![i.clone()], &[])?, i)));
            each.collect()
        };
        let by = |name: &str| named.iter().find(|(n, _)| n == name).map(|(_, v)| v);
        let known: &[&str] = match &**name {
            "sorted" | "min" | "max" => &["key", "reverse", "default"],
            "dict" => &[],
            _ if named.is_empty() => &[],
            _ => return Err(format!("{name}() is not known with named arguments here")),
        };
        if let Some((other, _)) = named.iter().find(|(n, _)| !known.contains(&&n[..])) {
            if &**name != "dict" {
                return Err(format!("{name}() has no argument {other}"));
            }
        }
        Ok(match &**name {
            "list" if arguments.is_empty() => list(Vec::new()),
            "tuple" if arguments.is_empty() => tuple(Vec::new()),
            "list" => list(one()?.items()?),
            "tuple" => tuple(one()?.items()?),
            "dict" => {
                let mut dict = Vec::new();
                match arguments.first() {
                    Some(Value::Dict(items)) => dict = items.to_vec(),
                    Some(pairs) => {
                        for pair in pairs.items()? {
                            match &pair.items()?[..] {
                                [key, value] => put(&mut dict, key.clone(), value.clone()),
                                _ => return Err("dict() needs pairs".into()),
                            }
                        }
                    }
                    None => {}
                }
                for (key, value) in named {
                    put(&mut dict, key[..].into(), value.clone());
                }
                Value::Dict(Rc::new(dict))
            }
            "map" | "filter" => {
                let [function, items] = &arguments[..] else {
                    return Err(format!("{name}() needs a function and one list here"));
                };
                let all = mapped(function, items)?.into_iter();
                list(match &**name {
                    "map" => all.map(|(value, _)| value).collect(),
                    _ => all.filter(|(v, _)| v.is_true()).map(|(_, i)| i).collect(),
                })
            }
            "len" => Value::Int(match one()? {
                Value::Str(text) => text.chars().count(),
                other => other.items()?.len(),
            } as i64),
            "str" => match arguments.is_empty() {
                true => "".into(),
                false => one()?.text().into(),
            },
            "bool" => Value::Bool(!arguments.is_empty() && one()?.is_true()),
            "float" => match one()? {
                Value::Str(text) => {
                    let value = parse_float(&text.replace('_', ""));
                    Value::Float(value.ok_or_else(|| format!("'{text}' is no number"))?)
                }
                other => Value::Float(other.needs_number()?),
            },
            "int" => match one()? {
                Value::Str(text) => {
                    let value = parse_int(&text.replace('_', ""));
                    Value::Int(value.ok_or_else(|| format!("'{text}' is no whole number"))?)
                }
                Value::Float(value) => whole(value.trunc())?,
                other => Value::Int(other.needs_int()?),
            },
            "abs" => match one()? {
                Value::Float(value) => Value::Float(value.abs()),
                other => Value::Int(other.needs_int()?.checked_abs().ok_or("too large")?),
            },
            "round" => {
                let value = arguments.first().ok_or("round() needs a number")?;
                match (arguments.get(1), value.int()) {
                    (None | Some(Value::None), Some(value)) => Value::Int(value),
                    (None | Some(Value::None), None) => {
                        whole(value.needs_number()?.round_ties_even())?
                    }
                    (Some(digits), _) => {
                        let (value, digits) = (value.needs_number()?, digits.needs_int()?);
                        let rounded = match usize::try_from(digits) {
                            // The digits as they are written, not times a power
                            // of ten.
                            Ok(digits) => format!("{value:.*}", digits.min(300)).parse().ok(),
                            Err(_) => {
                                let unit = 10f64.powi(digits.unsigned_abs().min(300) as i32);
                                Some((value / unit).round_ties_even() * unit)
                            }
                        };
                        let rounded = rounded.unwrap_or(value);
                        match arguments[0].int() {
                            Some(_) => whole(rounded)?,
                            None => Value::Float(rounded),
                        }
                    }
                }
            }
            "min" | "max" | "sorted" => {
                let items = match &arguments[..] {
                    [one] => one.items()?,
                    _ => arguments.clone(),
                };
                let mut keyed = match by("key") {
                    Some(function) => mapped(function, &list(items))?,
                    None => items.into_iter().map(|i| (i.clone(), i)).collect(),
                };
                if &**name == "sorted" {
                    let mut failed = None;
                    keyed.sort_by(|a, b| {
                        a.0.compare(&b.0)
                            .unwrap_or_else(|e| {
                                failed = Some(e);
                                None
                            })
                            .unwrap_or(Ordering::Equal)
                    });
                    if let Some(failed) = failed {
                        return Err(failed);
                    }
                    if by("reverse").is_some_and(Value::is_true) {
                        keyed.reverse();
                    }
                    return Ok(list(keyed.into_iter().map(|(_, item)| item).collect()));
                }
                let mut best: Option<(Value, Value)> = None;
                for item in keyed {
                    let better = match &best {
                        None => true,
                        Some(best) => {
                            let order = item.0.compare(&best.0)?;
                            order
                                == Some(if &**name == "min" {
                                    Ordering::Less
                                } else {
                                    Ordering::Greater
                                })
                        }
                    };
                    if better {
                        best = Some(item);
                    }
                }
                let best = best
                    .map(|(_, item)| item)
                    .or_else(|| by("default").cloned());
                best.ok_or_else(|| format!("{name}() of nothing"))?
            }
            "sum" => {
                let mut sum = arguments.get(1).cloned().unwrap_or(Value::Int(0));
                for item in arguments.first().ok_or("sum() of nothing")?.items()? {
                    sum = binary("+", &sum, &item)?;
                }
                sum
            }
            "all" => Value::Bool(one()?.items()?.iter().all(Value::is_true)),
            "any" => Value::Bool(one()?.items()?.iter().any(Value::is_true)),
            "reversed" => list(one()?.items()?.into_iter().rev().collect()),
            "enumerate" => {
                let start = arguments.get(1).map_or(Ok(0), Value::needs_int)?;
                let items = arguments.first().ok_or("enumerate() of nothing")?.items()?;
                let items = (start..).zip(items);
                list(items.map(|(k, i)| tuple(vec![Value::Int(k), i])).collect())
            }
            "zip" => {
                let all: Result<Vec<_>> = arguments.iter().map(Value::items).collect();
                let all = all?;
                let shortest = all.iter().map(Vec::len).min().unwrap_or(0);
                let row = |k: usize| tuple(all.iter().map(|items| items[k].clone()).collect());
                list((0..shortest).map(row).collect())
            }
            "range" => {
                let numbers: Result<Vec<_>> = arguments.iter().map(Value::needs_int).collect();
                let (from, to, step) = match numbers?[..] {
                    [to] => (0, to, 1),
                    [from, to] => (from, to, 1),
                    [from, to, step] if step != 0 => (from, to, step),
                    _ => return Err("range() needs one to three whole numbers".into()),
                };
                let steps = (to as f64 - from as f64) / step as f64;
                if steps > MOST as f64 {
                    return Err("range() is too long".into());
                }
                let steps = 0..steps.ceil().max(0.0) as i64;
                list(steps.map(|k| Value::Int(from + k * step)).collect())
            }
            _ => return Err(format!("{name}() is not known here")),
        })
    }

    fn method(
        &self,
        of: &Value,
        name: &str,
        arguments: &[Value],
        named: &[(String, Value)],
    ) -> Result<Value> {
        let unknown = || Err(format!("{}.{name}() is not known here", of.kind()));
        let first = || {
            arguments
                .first()
                .ok_or_else(|| format!("{name}() needs an argument"))
        };
        Ok(match of {
            Value::Dict(items) => match name {
                "get" => {
                    let other = arguments.get(1).cloned().unwrap_or(Value::None);
                    get(items, first()?).cloned().unwrap_or(other)
                }
                "keys" => list(items.iter().map(|(k, _)| k.clone()).collect()),
                "values" => list(items.iter().map(|(_, v)| v.clone()).collect()),
                "items" => {
                    let items = items.iter();
                    list(
                        items
                            .map(|(k, v)| tuple(vec![k.clone(), v.clone()]))
                            .collect(),
                    )
                }
                "copy" => of.clone(),
                _ => return unknown(),
            },
            Value::List(items) | Value::Tuple(items) => match name {
                "index" => {
                    let item = first()?;
                    let k = items.iter().position(|i| i.equals(item));
                    let k = k.ok_or_else(|| format!("{} is not in it", item.repr()))?;
                    Value::Int(k as i64)
                }
                "count" => {
                    let item = first()?;
                    Value::Int(items.iter().filter(|i| i.equals(item)).count() as i64)
                }
                "copy" => of.clone(),
                _ => return unknown(),
            },
            Value::Str(text) => {
                let same = |test: fn(char) -> bool| {
                    Value::Bool(!text.is_empty() && text.chars().all(test))
                };
                let stripped = || -> Result<Option<Vec<char>>> {
                    match arguments.first() {
                        Some(set) => Ok(Some(set.needs_text()?.chars().collect())),
                        None => Ok(None),
                    }
                };
                let of_set = |set: &Option<Vec<char>>, c: char| match set {
                    Some(set) => set.contains(&c),
                    None => c.is_whitespace(),
                };
                match name {
                    "lower" => text.to_lowercase().into(),
                    "upper" => text.to_uppercase().into(),
                    "capitalize" => {
                        let mut rest = text.chars();
                        let start = rest.next().map(|c| c.to_uppercase().to_string());
                        let rest = rest.as_str().to_lowercase();
                        format!("{}{rest}", start.unwrap_or_default()).into()
                    }
                    "strip" => {
                        let set = stripped()?;
                        text.trim_matches(|c| of_set(&set, c)).into()
                    }
                    "lstrip" => {
                        let set = stripped()?;
                        text.trim_start_matches(|c| of_set(&set, c)).into()
                    }
                    "rstrip" => {
                        let set = stripped()?;
                        text.trim_end_matches(|c| of_set(&set, c)).into()
                    }
                    "startswith" | "endswith" => {
                        let ends = match first()? {
                            Value::Tuple(all) => all.to_vec(),
                            one => vec![one.clone()],
                        };
                        let mut found = false;
                        for end in &ends {
                            let end = end.needs_text()?;
                            found |= match name {
                                "endswith" => text.ends_with(end),
                                _ => text.starts_with(end),
                            };
                        }
                        Value::Bool(found)
                    }
                    "replace" => {
                        let with = arguments.get(1).ok_or("replace() needs two texts")?;
                        text.replace(first()?.needs_text()?, with.needs_text()?)
                            .into()
                    }
                    "find" => {
                        let at = text.find(first()?.needs_text()?);
                        Value::Int(at.map_or(-1, |at| text[..at].chars().count() as i64))
                    }
                    "count" => match first()?.needs_text()? {
                        "" => Value::Int(text.chars().count() as i64 + 1),
                        part => Value::Int(text.matches(part).count() as i64),
                    },
                    "split" => {
                        let parts: Vec<&str> = match arguments {
                            [] | [Value::None] => text.split_whitespace().collect(),
                            [by] => match by.needs_text()? {
                                "" => return Err("split() by nothing".into()),
                                by => text.split(by).collect(),
                            },
                            [by, most, ..] => {
                                let most = usize::try_from(most.needs_int()?);
                                let most = most.map_or(usize::MAX, |most| most.saturating_add(1));
                                text.splitn(most, by.needs_text()?).collect()
                            }
                        };
                        list(parts.into_iter().map(Value::from).collect())
                    }
                    "join" => {
                        let items = first()?.items()?;
                        let items: Result<Vec<_>> = items.iter().map(Value::needs_text).collect();
                        items?.join(text).into()
                    }
                    "isdigit" => same(|c| c.is_ascii_digit()),
                    "isalpha" => same(char::is_alphabetic),
                    "isalnum" => same(char::is_alphanumeric),
                    "format" => format_text(text, arguments, named)?.into(),
                    _ => return unknown(),
                }
            }
            _ => return unknown(),
        })
    }
}

fn slice(of: &Value, [from, to, step]: [Option<i64>; 3]) -> Result<Value> {
    let items = of.items()?;
    let length = items.len() as i64;
    let step = step.unwrap_or(1);
    if step == 0 {
        return Err("a slice needs a step".into());
    }
    let bound = |k: i64| if k < 0 { k + length } else { k };
    let mut found = Vec::new();
    if step > 0 {
        let from = from.map_or(0, bound).clamp(0, length);
        let to = to.map_or(length, bound).clamp(0, length);
        let mut k = from;
        while k < to {
            found.push(items[k as usize].clone());
            k = k.saturating_add(step);
        }
    } else {
        let from = from.map_or(length - 1, bound).clamp(-1, length - 1);
        let to = to.map_or(-1, |k| bound(k).clamp(-1, length - 1));
        let mut k = from;
        while k > to {
            found.push(items[k as usize].clone());
            k = k.saturating_add(step);
        }
    }
    Ok(match of {
        Value::Str(_) => found.iter().map(Value::text).collect::<String>().into(),
        Value::Tuple(_) => tuple(found),
        _ => list(found),
    })
}

fn binary(operator: &str, left: &Value, right: &Value) -> Result<Value> {
    match (operator, left, right) {
        ("+", Value::Str(a), Value::Str(b)) => return Ok(format!("{a}{b}").into()),
        ("+", Value::List(a), Value::List(b)) => {
            return Ok(list(a.iter().chain(b.iter()).cloned().collect()));
        }
        ("+", Value::Tuple(a), Value::Tuple(b)) => {
            return Ok(tuple(a.iter().chain(b.iter()).cloned().collect()));
        }
        ("*", Value::Str(_) | Value::List(_) | Value::Tuple(_), times) if times.int().is_some() => {
            let times = usize::try_from(times.needs_int()?).unwrap_or(0);
            let items = left.items()?;
            if times.saturating_mul(items.len()) > MOST {
                return Err("this gets too long".into());
            }
            let all = || items.iter().cycle().take(times * items.len()).cloned();
            return Ok(match left {
                Value::Str(text) => text.repeat(times).into(),
                Value::Tuple(_) => tuple(all().collect()),
                _ => list(all().collect()),
            });
        }
        ("*", times, Value::Str(_) | Value::List(_) | Value::Tuple(_)) if times.int().is_some() => {
            return binary("*", right, left);
        }
        ("%", Value::Str(text), _) => return percent(text, right).map(Value::from),
        ("|", Value::Dict(a), Value::Dict(b)) => {
            let mut all = a.to_vec();
            for (key, value) in b.iter() {
                put(&mut all, key.clone(), value.clone());
            }
            return Ok(Value::Dict(Rc::new(all)));
        }
        _ => {}
    }
    let wrong = || {
        let (a, b) = (left.repr(), right.repr());
        format!(
            "{a} {operator} {b} makes no sense: {} and {}",
            left.kind(),
            right.kind()
        )
    };
    if let (Some(a), Some(b)) = (left.int(), right.int()) {
        let by_zero = || "a division by zero".to_string();
        let value = match operator {
            "+" => a.checked_add(b),
            "-" => a.checked_sub(b),
            "*" => a.checked_mul(b),
            "//" | "%" if b == 0 => return Err(by_zero()),
            "//" => a.checked_div_euclid(b).map(|q| {
                // Towards minus infinity, also if both are negative.
                if b < 0 && a.rem_euclid(b) != 0 {
                    q - 1
                } else {
                    q
                }
            }),
            "%" => a.checked_rem(b).map(|r| {
                if r != 0 && (r < 0) != (b < 0) {
                    r + b
                } else {
                    r
                }
            }),
            "**" if b >= 0 => u32::try_from(b).ok().and_then(|b| a.checked_pow(b)),
            "<<" => u32::try_from(b).ok().and_then(|b| a.checked_shl(b)),
            ">>" => u32::try_from(b).ok().and_then(|b| a.checked_shr(b)),
            "&" | "|" | "^" => {
                let value = match operator {
                    "&" => a & b,
                    "|" => a | b,
                    _ => a ^ b,
                };
                return Ok(match (left, right) {
                    (Value::Bool(_), Value::Bool(_)) => Value::Bool(value != 0),
                    _ => Value::Int(value),
                });
            }
            _ => None,
        };
        if let Some(value) = value {
            return Ok(Value::Int(value));
        }
        // Too large for a whole number, or none.
    }
    let (Some(a), Some(b)) = (left.number(), right.number()) else {
        return Err(wrong());
    };
    Ok(Value::Float(match operator {
        "+" => a + b,
        "-" => a - b,
        "*" => a * b,
        "/" | "//" | "%" if b == 0.0 => return Err("a division by zero".into()),
        "/" => a / b,
        "//" => (a / b).floor(),
        "%" => {
            let rest = a % b;
            if rest != 0.0 && (rest < 0.0) != (b < 0.0) {
                rest + b
            } else {
                rest
            }
        }
        "**" => return finite(a.powf(b), &[a, b]),
        _ => return Err(wrong()),
    }))
}

fn math(name: &str, arguments: &[Value]) -> Result<Value> {
    if name == "fsum" {
        let items = arguments.first().ok_or("fsum() of nothing")?.items()?;
        let each: Result<Vec<_>> = items.iter().map(Value::needs_number).collect();
        return Ok(Value::Float(each?.iter().sum()));
    }
    let numbers: Result<Vec<_>> = arguments.iter().map(Value::needs_number).collect();
    let numbers = numbers?;
    let value = match (name, &numbers[..]) {
        ("floor" | "ceil" | "trunc", &[_]) if arguments[0].int().is_some() => {
            return Ok(Value::Int(arguments[0].needs_int()?));
        }
        ("floor", &[x]) => return whole(x.floor()),
        ("ceil", &[x]) => return whole(x.ceil()),
        ("trunc", &[x]) => return whole(x.trunc()),
        ("log", &[x]) => x.ln(),
        ("log", &[x, base]) => x.ln() / base.ln(),
        ("atan2", &[y, x]) => y.atan2(x),
        ("pow", &[x, y]) => x.powf(y),
        ("fmod", &[x, y]) => x % y,
        ("copysign", &[x, y]) => x.copysign(y),
        ("hypot", &[x, y]) => x.hypot(y),
        ("isnan", &[x]) => return Ok(Value::Bool(x.is_nan())),
        ("isinf", &[x]) => return Ok(Value::Bool(x.is_infinite())),
        ("isfinite", &[x]) => return Ok(Value::Bool(x.is_finite())),
        ("isclose", &[a, b]) => {
            let near = (a - b).abs() <= 1e-9 * a.abs().max(b.abs());
            return Ok(Value::Bool(a == b || near));
        }
        (_, &[x]) => match function1(name) {
            Some(function) => function(x),
            None => return Err(format!("{name}() needs more arguments")),
        },
        _ => {
            return Err(format!(
                "{name}() is not known with {} arguments",
                numbers.len()
            ))
        }
    };
    finite(value, &numbers).map_err(|_| {
        let numbers: Vec<_> = numbers.iter().map(|v| float(*v)).collect();
        format!("{name}({}) has no value", numbers.join(", "))
    })
}

/// How a value is written, as after the colon in `{:>8.3f}`.
#[derive(Default)]
struct Spec {
    fill: Option<char>,
    align: Option<char>,
    sign: Option<char>,
    zeros: bool,
    width: usize,
    digits: Option<usize>,
    kind: Option<char>,
}

impl Spec {
    fn parse(text: &str) -> Result<Self> {
        let wrong = || format!("the format '{text}' is not known here");
        let chars: Vec<char> = text.chars().collect();
        let mut spec = Self::default();
        let mut k = 0;
        let is_align = |c: Option<&char>| c.is_some_and(|c| "<>^=".contains(*c));
        if is_align(chars.get(1)) {
            (spec.fill, spec.align) = (Some(chars[0]), Some(chars[1]));
            k = 2;
        } else if is_align(chars.first()) {
            spec.align = Some(chars[0]);
            k = 1;
        }
        if let Some(sign) = chars.get(k).filter(|c| "+- ".contains(**c)) {
            spec.sign = Some(*sign);
            k += 1;
        }
        if chars.get(k) == Some(&'0') {
            spec.zeros = true;
            k += 1;
        }
        let mut number = || {
            let start = k;
            while chars.get(k).is_some_and(char::is_ascii_digit) {
                k += 1;
            }
            let digits: String = chars[start..k].iter().collect();
            digits.parse::<usize>().ok().map(|n| n.min(1_000))
        };
        spec.width = number().unwrap_or(0);
        if chars.get(k) == Some(&'.') {
            k += 1;
            let mut digits = 0;
            while let Some(digit) = chars.get(k).and_then(|c| c.to_digit(10)) {
                digits = (10 * digits + digit as usize).min(1_000);
                k += 1;
            }
            spec.digits = Some(digits);
        }
        if let Some(&kind) = chars.get(k) {
            spec.kind = Some(kind);
            k += 1;
        }
        match k == chars.len() {
            true => Ok(spec),
            false => Err(wrong()),
        }
    }

    fn write(&self, value: &Value) -> Result<String> {
        let number = value.number().is_some() && !matches!(value, Value::Bool(_));
        let general = |x: f64, digits: usize, short: bool| {
            // The shorter of both ways, without zeros at the end.
            let digits = digits.max(1);
            let scientific = format!("{x:.*e}", digits - 1);
            let (body, power) = scientific.split_once('e').unwrap_or((&scientific, "0"));
            let power: i32 = power.parse().unwrap_or(0);
            let cut = |text: &str| match text.contains('.') && short {
                true => text.trim_end_matches('0').trim_end_matches('.').to_string(),
                false => text.to_string(),
            };
            if x != 0.0 && (power < -4 || power >= digits as i32) {
                let sign = if power < 0 { '-' } else { '+' };
                return format!("{}e{sign}{:02}", cut(body), power.abs());
            }
            let after = (digits as i32 - 1 - power).max(0) as usize;
            cut(&format!("{x:.after$}"))
        };
        let body = match self.kind {
            Some('f' | 'F') => format!("{:.*}", self.digits.unwrap_or(6), value.needs_number()?),
            Some('e') => {
                let text = format!("{:.*e}", self.digits.unwrap_or(6), value.needs_number()?);
                let (body, power) = text.split_once('e').unwrap_or((&text, "0"));
                let power: i32 = power.parse().unwrap_or(0);
                let sign = if power < 0 { '-' } else { '+' };
                format!("{body}e{sign}{:02}", power.abs())
            }
            Some('g') => general(value.needs_number()?, self.digits.unwrap_or(6), true),
            Some('%') => {
                format!(
                    "{:.*}%",
                    self.digits.unwrap_or(6),
                    100.0 * value.needs_number()?
                )
            }
            Some('d' | 'i') => match value {
                Value::Float(x) => format!("{}", x.trunc()),
                other => other.needs_int()?.to_string(),
            },
            Some('x') => format!("{:x}", value.needs_int()?),
            Some('r') => value.repr(),
            None | Some('s') => match (self.digits, value) {
                (Some(digits), Value::Float(x)) => general(*x, digits, true),
                (Some(most), other) => other.text().chars().take(most).collect(),
                _ => value.text(),
            },
            Some(kind) => return Err(format!("the format '{kind}' is not known here")),
        };
        let (minus, digits) = match body.strip_prefix('-') {
            Some(digits) if number => ("-", digits),
            _ => (
                match self.sign {
                    Some('+') if number => "+",
                    Some(' ') if number => " ",
                    _ => "",
                },
                &body[..],
            ),
        };
        let length = minus.chars().count() + digits.chars().count();
        let missing = self.width.saturating_sub(length);
        let fill = self.fill.unwrap_or(if self.zeros { '0' } else { ' ' });
        let pad = |n: usize| fill.to_string().repeat(n);
        let usual = match (self.zeros, number) {
            (true, true) => '=',
            (_, true) => '>',
            _ => '<',
        };
        Ok(match self.align.unwrap_or(usual) {
            '=' => format!("{minus}{}{digits}", pad(missing)),
            '>' => format!("{}{minus}{digits}", pad(missing)),
            '^' => {
                let left = missing / 2;
                format!("{}{minus}{digits}{}", pad(left), pad(missing - left))
            }
            _ => format!("{minus}{digits}{}", pad(missing)),
        })
    }
}

/// `text.format(...)`
fn format_text(text: &str, arguments: &[Value], named: &[(String, Value)]) -> Result<String> {
    let mut out = String::new();
    let mut rest = text;
    let mut next = 0;
    while let Some(at) = rest.find(['{', '}']) {
        out.push_str(&rest[..at]);
        let sign = &rest[at..at + 1];
        rest = &rest[at + 1..];
        if rest.starts_with(sign) {
            out.push_str(sign);
            rest = &rest[1..];
            continue;
        }
        let end = rest.find('}').filter(|_| sign == "{");
        let end = end.ok_or("a '{' or '}' is alone in the text to format")?;
        let (field, spec) = match rest[..end].split_once(':') {
            Some(parts) => parts,
            None => (&rest[..end], ""),
        };
        let field = match field {
            "" => {
                next += 1;
                (next - 1).to_string()
            }
            field => field.to_string(),
        };
        let value = match field.parse::<usize>() {
            Ok(k) => arguments.get(k),
            Err(_) => named.iter().find(|(n, _)| *n == field).map(|(_, v)| v),
        };
        let value = value.ok_or_else(|| format!("there is nothing for '{{{field}}}'"))?;
        out.push_str(&Spec::parse(spec)?.write(value)?);
        rest = &rest[end + 1..];
    }
    out.push_str(rest);
    Ok(out)
}

/// `text % values`
fn percent(text: &str, values: &Value) -> Result<String> {
    let values = match values {
        Value::Tuple(values) => values.to_vec(),
        one => vec![one.clone()],
    };
    let mut values = values.iter();
    let mut out = String::new();
    let mut parts = text.split('%');
    out.push_str(parts.next().unwrap_or(""));
    while let Some(part) = parts.next() {
        if part.is_empty() {
            // Two of them stand for one.
            out.push('%');
            out.push_str(parts.next().unwrap_or(""));
            continue;
        }
        let end = part.find(|c: char| c.is_ascii_alphabetic());
        let end = end.ok_or("a '%' without a kind")? + 1;
        let value = values.next().ok_or("too few values for the text")?;
        // It is to the right here, whatever it is.
        let spec = match part.strip_prefix('-') {
            Some(_) => format!("<{}", &part[1..end]),
            None if part.starts_with('0') || matches!(value, Value::Str(_)) => part[..end].into(),
            None => format!(">{}", &part[..end]),
        };
        let mut spec = Spec::parse(&spec)?;
        if spec.align.is_none() && matches!(value, Value::Str(_)) {
            spec.align = Some('>');
        }
        let _ = write!(out, "{}{}", spec.write(value)?, &part[end..]);
    }
    match values.next() {
        None => Ok(out),
        Some(_) => Err("too many values for the text".into()),
    }
}
