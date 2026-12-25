use super::*;

const HEAD: &str = r#"<robot name="r" xmlns:xacro="http://www.ros.org/wiki/xacro">"#;

fn files(all: &[(&str, &str)]) -> Files {
    let mut files = Files::default();
    for (path, text) in all {
        files.add(path, Some(text.as_bytes().to_vec()));
    }
    files
}

fn run(body: &str, arguments: &[(&str, &str)]) -> Result<Xacro, Box<XacroError>> {
    let more = r#"<xacro:property name="size" value="7"/><xacro:macro name="part"><part v="${size}"/></xacro:macro>"#;
    let files = files(&[
        ("bot/package.xml", "<package><name>my_bot</name></package>"),
        ("bot/urdf/a.xacro", &format!("{HEAD}{body}</robot>")),
        ("bot/urdf/more.xacro", &format!("{HEAD}{more}</robot>")),
        (
            "bot/config/small/size.yaml",
            "arm: {length: !millimeters 500, up: yes}\nlist: [1, 2.50, a b]",
        ),
        ("bot/config/large10/size.yaml", "arm: {length: 2.0}"),
        ("bot/config/large9/size.yaml", "arm: {length: 1.0}"),
        ("bot/config/empty/other.yaml", ""),
    ]);
    let arguments = arguments.iter();
    let arguments: Vec<_> = arguments
        .map(|(n, v)| (n.to_string(), v.to_string()))
        .collect();
    from_files(&files, "bot/urdf/a.xacro", &arguments)
}

/// What is in the robot, in one line.
fn made(body: &str) -> String {
    let urdf = run(body, &[]).unwrap_or_else(|e| panic!("{body}: {e}"));
    let lines = urdf.urdf.lines().skip(2).map(str::trim);
    lines.filter(|l| *l != "</robot>").collect()
}

fn fails(body: &str) -> String {
    run(body, &[]).map(|made| made.urdf).unwrap_err().what
}

fn expression(text: &str) -> String {
    let text = text.replace('&', "&amp;").replace('<', "&lt;");
    format!("<a v=\"${{{}}}\"/>", text.replace('"', "&quot;"))
}

#[test]
fn works_out_expressions_like_python() {
    // All of them are what Python 3.12 says.
    for (text, wanted) in [
        ("7//-2", "-4"),
        ("-7 % 3", "2"),
        ("-2**2 + 2**-1", "-3.5"),
        ("0.1+0.2", "0.30000000000000004"),
        ("1e16", "1e+16"),
        ("0.00001", "1e-05"),
        ("2*3.0", "6.0"),
        ("radians(90)", "1.5707963267948966"),
        ("round(2.675, 2)", "2.67"),
        ("round(2.5)", "2"),
        ("1 < 2 < 3 and 'a' not in 'xyz'", "True"),
        ("'b' if [] else dict(k=[1, 'x'])", "{'k': [1, 'x']}"),
        ("[a*b for a, b in [(1, 2), (3, 4)] if a > 1]", "[12]"),
        ("max([1, 2], key=lambda v: -v)", "1"),
        ("'%05.1f' % 3.14159", "003.1"),
        ("'%03d %s' % (7, 1.0)", "007 1.0"),
        ("'a_b_c'.split('_')[-1] + 'abc'[::-1]", "ccba"),
        ("len(range(0, 10, 3))", "4"),
        ("math.floor(-2.5)", "-3"),
    ] {
        let wanted = format!("<a v=\"{wanted}\"/>");
        assert_eq!(made(&expression(text)), wanted, "{text}");
    }
    for (text, why) in [
        ("1/0", "division by zero"),
        ("nothing + 1", "'nothing' is not defined"),
        ("'a' + 1", "makes no sense"),
        ("(1", "')' is missing"),
        ("''.__class__", "not allowed"),
        ("[0]*9999999", "too long"),
        ("sqrt(-1)", "no value"),
        ("[1][2]", "no item 2"),
    ] {
        let said = fails(&expression(text));
        assert!(said.contains(why), "{text}: {said}");
    }
    let deep = format!("{}1{}", "(".repeat(5_000), ")".repeat(5_000));
    assert!(fails(&expression(&deep)).contains("too many"));
}

#[test]
fn expands_macros_with_blocks_and_scopes() {
    for (body, wanted) in [
        // Worked out when it is needed.
        (
            r#"<xacro:property name="a" value="${b}"/><xacro:property name="b" value="2"/><x v="${a + 1}"/>"#,
            r#"<x v="3"/>"#,
        ),
        (
            r#"<xacro:macro name="m" params="a b:='p q' c:=^|4 *one **all"><x v="${a} ${b} ${c}"/><xacro:insert_block name="all"/><xacro:insert_block name="one"/></xacro:macro><xacro:property name="c" value="5"/><xacro:m a="1"><o i="${c}"/><q><i1/><i2/></q></xacro:m>"#,
            r#"<x v="1 p q 5"/><i1/><i2/><o i="5"/>"#,
        ),
        (
            r#"<xacro:macro name="m"><xacro:property name="r" value="3" scope="parent"/></xacro:macro><xacro:m/><x v="${r}"/>"#,
            r#"<x v="3"/>"#,
        ),
        (
            r#"<xacro:macro name="m" params="n"><i v="${n}"/><xacro:if value="${n != 1}"><xacro:m n="${n - 1}"/></xacro:if></xacro:macro><xacro:call macro="m" n="3"/>"#,
            r#"<i v="3"/><i v="2"/><i v="1"/>"#,
        ),
        (
            r#"<xacro:include filename="more.xacro" ns="s"/><xacro:s.part/><x v="${s.size}"/>"#,
            r#"<part v="7"/><x v="7"/>"#,
        ),
        (
            r#"<xacro:include filename="$(find my_bot)/urdf/m*.xacro"/><xacro:part/>"#,
            r#"<part v="7"/>"#,
        ),
        (
            r#"<xacro:include filename="none.xacro" optional="true"/><t><xacro:attribute name="n" value="${1}"/>$${x}</t>"#,
            r#"<t n="1">${x}</t>"#,
        ),
        (
            r#"<xacro:property name="y" value="${xacro.load_yaml('../config/small/size.yaml')}"/><x v="${y.arm.length} ${y['list']} ${y.arm.up}"/>"#,
            r#"<x v="0.5 [1, 2.5, 'a b'] True"/>"#,
        ),
    ] {
        assert_eq!(made(body), wanted, "{body}");
    }
    for (body, why) in [
        (r#"<xacro:none/>"#, "no macro 'none'"),
        (r#"<xacro:if value="maybe"/>"#, "neither true nor false"),
        (r#"<x v="$(arg must)"/>"#, "'must' has to be set"),
        (
            r#"<xacro:property name="a" value="${a}"/><x v="${a}"/>"#,
            "defined by itself",
        ),
        (
            r#"<xacro:macro name="m"><xacro:m/></xacro:macro><xacro:m/>"#,
            "without an end",
        ),
        (
            r#"<xacro:macro name="m" params="a b"/><xacro:m a="1"/>"#,
            "needs b",
        ),
    ] {
        let said = fails(body);
        assert!(said.contains(why), "{body}: {said}");
    }
}

#[test]
fn says_what_a_file_can_be_asked_for() {
    let body = r#"<xacro:arg name="kind" default="larger"/><xacro:arg name="tall" default="false"/>
        <xacro:property name="size" value="${xacro.load_yaml('$(find my_bot)/config/$(arg kind)/size.yaml')}"/>
        <x v="${size['arm']['length']}" mesh="$(find other)/x.stl"/>"#;
    // There is no such one, but others.
    let error = run(body, &[]).unwrap_err();
    assert_eq!(error.unread, Some("bot/config/larger/size.yaml".into()));
    let choices = &error.to_choose().unwrap().choices;
    assert_eq!(choices[..], ["large9", "large10", "small"], "{error}");
    let closest = error.closest_choice().unwrap();
    assert_eq!(closest, ("kind".into(), "large9".into()));

    let made = run(body, &[("kind", "small"), ("wide", "1")]).unwrap();
    let wanted = r#"<x v="0.5" mesh="package://other/x.stl"/>"#;
    assert!(made.urdf.contains(wanted), "{}", made.urdf);
    assert_eq!(made.missing_packages, ["other"]);
    assert!(made.warnings.len() == 1 && made.warnings[0].contains("'wide'"));
    let [kind, tall] = &made.arguments[..] else {
        panic!("{:?}", made.arguments);
    };
    assert_eq!((&kind.value[..], kind.choices.len()), ("small", 3));
    assert!(tall.value == "false" && tall.choices.is_empty());
    assert_eq!(made.files.len(), 2);
    // Only now it is needed.
    let said = fails(r#"<xacro:include filename="$(find other)/urdf/b.xacro"/>"#);
    assert!(said.contains("the package 'other' is needed"), "{said}");
}

#[test]
fn reads_parameters_with_all_kinds_of_defaults() {
    let read = parameters("a b:=${1 + 1} c := 'x y'z d=^ e:=^|$(arg f) *g h:= ");
    let read: Vec<_> = read
        .iter()
        .map(|p| (&p.name[..], p.forward, p.default.as_deref()))
        .collect();
    let wanted = [
        ("a", false, None),
        ("b", false, Some("${1 + 1}")),
        ("c", false, Some("'x y'z")),
        ("d", true, None),
        ("e", true, Some("$(arg f)")),
        ("*g", false, None),
        ("h", false, None),
    ];
    assert_eq!(read, wanted);
}
