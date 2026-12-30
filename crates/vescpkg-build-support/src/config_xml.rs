//! Build-time XML minification for embedded VESC Tool `ConfigParams` assets.

/// Minify a VESC Tool `ConfigParams` XML document for embedding in firmware.
///
/// Strips bytes that VESC Tool never displays in its settings UI while keeping
/// visible labels, values, ranges, enums, serialization order, grouping, and
/// description text (including `<ul>`/`<li>`, `<br>`, `<b>`, `<i>`, and `<u>`
/// formatting):
///
/// - XML comments and whitespace between tags
/// - `<cDefine>` tags (used only by desktop C-header export)
/// - Tags whose value matches `ConfigParam::reset()` defaults in VESC Tool
///   (`editorScale=1`, `vTxDoubleScale=1`, empty `suffix`, `editAsPercentage=0`,
///   `showDisplay=0`, `transmittable=1`, `maxLen=0`)
/// - Qt Designer `RichText` HTML boilerplate inside `<description>`
///
/// Source XML files remain untouched; run this from a build script before
/// compressing into Qt's `qCompress` framing.
#[must_use]
pub fn minify_config_xml(xml: &str) -> String {
    let mut out = String::with_capacity(xml.len());
    let mut rest = xml;

    while let Some(lt) = rest.find('<') {
        let text = &rest[..lt];
        // Drop pure formatting whitespace between tags; keep element text intact.
        if !text.trim().is_empty() || (!out.ends_with('>') && !out.is_empty()) {
            out.push_str(text);
        }
        rest = &rest[lt..];

        if let Some(after_comment) = rest.strip_prefix("<!--") {
            if let Some(end) = after_comment.find("-->") {
                rest = &after_comment[end + 3..];
                continue;
            }
            out.push_str(rest);
            break;
        }

        let Some(gt) = rest.find('>') else {
            out.push_str(rest);
            break;
        };
        let open_tag = &rest[..=gt];
        rest = &rest[gt + 1..];

        if open_tag.starts_with("</") || open_tag.starts_with("<?") || open_tag.starts_with("<!") {
            out.push_str(open_tag);
            continue;
        }

        let Some(tag_name) = parse_open_tag_name(open_tag) else {
            out.push_str(open_tag);
            continue;
        };

        if open_tag.ends_with("/>") {
            if !matches!(tag_name, "cDefine" | "suffix") {
                out.push_str(open_tag);
            }
            continue;
        }

        let close_tag = format!("</{tag_name}>");
        if is_removable_leaf_tag(tag_name)
            && let Some(close_idx) = rest.find(&close_tag)
            && !rest[..close_idx].contains('<')
        {
            let value = &rest[..close_idx];
            rest = &rest[close_idx + close_tag.len()..];
            if tag_name == "description" {
                let minified = minify_description(value);
                if minified.is_empty() {
                    out.push_str("<description/>");
                } else {
                    out.push_str("<description>");
                    out.push_str(&minified);
                    out.push_str("</description>");
                }
            } else if !should_omit_tag(tag_name, value) {
                out.push_str(open_tag);
                out.push_str(value);
                out.push_str(&close_tag);
            }
            continue;
        }

        out.push_str(open_tag);
    }

    if !rest.trim().is_empty() {
        out.push_str(rest);
    }
    out
}

fn parse_open_tag_name(open_tag: &str) -> Option<&str> {
    let inner = open_tag
        .strip_prefix('<')?
        .strip_suffix('>')?
        .trim_end_matches('/');
    let name = inner.split_whitespace().next()?;
    (!name.is_empty()).then_some(name)
}

fn is_removable_leaf_tag(tag: &str) -> bool {
    matches!(
        tag,
        "cDefine"
            | "description"
            | "editorScale"
            | "vTxDoubleScale"
            | "suffix"
            | "editAsPercentage"
            | "showDisplay"
            | "transmittable"
            | "maxLen"
    )
}

fn should_omit_tag(tag: &str, value: &str) -> bool {
    match tag {
        "cDefine" => true,
        "suffix" => value.is_empty(),
        "editorScale" | "vTxDoubleScale" => is_unit_decimal(value),
        "editAsPercentage" | "showDisplay" | "maxLen" => value.trim() == "0",
        "transmittable" => value.trim() == "1",
        _ => false,
    }
}

fn is_unit_decimal(value: &str) -> bool {
    let value = value.trim();
    if value == "1" {
        return true;
    }
    value
        .strip_prefix("1.")
        .is_some_and(|frac| !frac.is_empty() && frac.bytes().all(|b| b == b'0'))
}

fn minify_description(xml_text: &str) -> String {
    let unescaped = unescape_xml(xml_text);
    let Some(body) = extract_html_body(&unescaped) else {
        return xml_text.trim().to_owned();
    };
    let html = strip_qt_html(body);
    if html.is_empty() {
        return String::new();
    }
    escape_xml_text(&html.replace("&quot;", "\"").replace("&apos;", "'"))
}

fn unescape_xml(input: &str) -> String {
    let mut out = String::with_capacity(input.len());
    let mut rest = input;
    while let Some(amp) = rest.find('&') {
        out.push_str(&rest[..amp]);
        rest = &rest[amp..];
        if let Some(semi) = rest.find(';') {
            let entity = &rest[..=semi];
            let replacement = match entity {
                "&lt;" => Some("<"),
                "&gt;" => Some(">"),
                "&quot;" => Some("\""),
                "&apos;" => Some("'"),
                "&amp;" => Some("&"),
                _ => None,
            };
            if let Some(ch) = replacement {
                out.push_str(ch);
                rest = &rest[semi + 1..];
                continue;
            }
        }
        out.push('&');
        rest = &rest[1..];
    }
    out.push_str(rest);
    out
}

fn escape_xml_text(input: &str) -> String {
    let mut out = String::with_capacity(input.len());
    for ch in input.chars() {
        match ch {
            '&' => out.push_str("&amp;"),
            '<' => out.push_str("&lt;"),
            '>' => out.push_str("&gt;"),
            _ => out.push(ch),
        }
    }
    out
}

fn extract_html_body(html: &str) -> Option<&str> {
    let body_start = html.find("<body")?;
    let content_start = body_start + html[body_start..].find('>')? + 1;
    let body_end = html[content_start..].rfind("</body>")?;
    Some(&html[content_start..content_start + body_end])
}

fn style_tags(attrs: &str) -> [bool; 3] {
    [
        attrs.contains("font-weight:600"),
        attrs.contains("font-style:italic"),
        attrs.contains("text-decoration: underline"),
    ]
}

fn push_style_open(out: &mut String, flags: [bool; 3]) {
    if flags[0] {
        out.push_str("<b>");
    }
    if flags[1] {
        out.push_str("<i>");
    }
    if flags[2] {
        out.push_str("<u>");
    }
}

fn push_style_close(out: &mut String, flags: [bool; 3]) {
    if flags[2] {
        out.push_str("</u>");
    }
    if flags[1] {
        out.push_str("</i>");
    }
    if flags[0] {
        out.push_str("</b>");
    }
}

fn strip_qt_html(body: &str) -> String {
    let mut out = String::with_capacity(body.len());
    let mut span_stack: Vec<[bool; 3]> = Vec::new();
    let mut li_stack: Vec<[bool; 3]> = Vec::new();
    let mut paragraph_empty = false;
    let mut rest = body;

    while let Some(lt) = rest.find('<') {
        let text = &rest[..lt];
        for ch in text.chars() {
            if ch != '\r' && ch != '\n' {
                out.push(ch);
            }
        }
        rest = &rest[lt..];

        let Some(gt) = rest.find('>') else {
            out.push_str(rest);
            break;
        };
        let tag = &rest[..=gt];
        rest = &rest[gt + 1..];

        if tag.starts_with("<ul") && is_tag_boundary(tag, 3) {
            out.push_str("<ul>");
        } else if tag == "</ul>" {
            out.push_str("</ul>");
        } else if tag.starts_with("<li") && is_tag_boundary(tag, 3) {
            let flags = style_tags(tag);
            out.push_str("<li>");
            push_style_open(&mut out, flags);
            li_stack.push(flags);
        } else if tag == "</li>" {
            if let Some(flags) = li_stack.pop() {
                push_style_close(&mut out, flags);
            }
            out.push_str("</li>");
        } else if tag.starts_with("<span") && is_tag_boundary(tag, 5) {
            let flags = style_tags(tag);
            push_style_open(&mut out, flags);
            span_stack.push(flags);
        } else if tag == "</span>" {
            if let Some(flags) = span_stack.pop() {
                push_style_close(&mut out, flags);
            }
        } else if tag.starts_with("<p") && is_tag_boundary(tag, 2) {
            paragraph_empty = tag.contains("qt-paragraph-type:empty");
        } else if tag == "</p>" {
            if !paragraph_empty {
                out.push_str("<br>");
            }
            paragraph_empty = false;
        } else if tag.starts_with("<br") && is_tag_boundary(tag, 3) {
            out.push_str("<br>");
        } else {
            out.push_str(tag);
        }
    }

    for ch in rest.chars() {
        if ch != '\r' && ch != '\n' {
            out.push(ch);
        }
    }

    let collapsed = collapse_html_inter_tag_whitespace(&out);
    let mut trimmed = collapsed.trim();
    while let Some(next) = trimmed.strip_prefix("<br>") {
        trimmed = next;
    }
    while let Some(next) = trimmed.strip_suffix("<br>") {
        trimmed = next;
    }
    trimmed.to_owned()
}

fn is_tag_boundary(tag: &str, name_len: usize) -> bool {
    tag.as_bytes()
        .get(name_len)
        .is_some_and(|b| matches!(b, b'>' | b'/' | b' ' | b'\t' | b'\r' | b'\n'))
}

fn collapse_html_inter_tag_whitespace(input: &str) -> String {
    let mut out = String::with_capacity(input.len());
    let mut rest = input;
    while let Some(gt) = rest.find('>') {
        out.push_str(&rest[..=gt]);
        rest = &rest[gt + 1..];
        let trimmed = rest.trim_start();
        if trimmed.starts_with('<') {
            rest = trimmed;
        }
    }
    out.push_str(rest);
    out
}

#[cfg(test)]
mod tests {
    use super::minify_config_xml;

    #[test]
    fn strips_comments_whitespace_cdefine_and_default_tags() {
        let input = r#"<?xml version="1.0" encoding="UTF-8"?>
<ConfigParams>
    <!-- comment -->
    <Params>
        <kp>
            <longName>Angle P</longName>
            <type>1</type>
            <transmittable>1</transmittable>
            <cDefine>CFG_DFLT_KP</cDefine>
            <editorScale>1</editorScale>
            <vTxDoubleScale>10</vTxDoubleScale>
            <editAsPercentage>0</editAsPercentage>
            <showDisplay>0</showDisplay>
            <suffix></suffix>
            <maxLen>0</maxLen>
            <valDouble>20</valDouble>
        </kp>
        <flag>
            <longName>Flag</longName>
            <transmittable>0</transmittable>
            <editorScale>100</editorScale>
            <vTxDoubleScale>1.00</vTxDoubleScale>
            <editAsPercentage>1</editAsPercentage>
            <showDisplay>1</showDisplay>
            <suffix> °</suffix>
            <maxLen>16</maxLen>
        </flag>
    </Params>
</ConfigParams>
"#;
        let expected = concat!(
            r#"<?xml version="1.0" encoding="UTF-8"?>"#,
            "<ConfigParams><Params>",
            "<kp><longName>Angle P</longName><type>1</type><vTxDoubleScale>10</vTxDoubleScale><valDouble>20</valDouble></kp>",
            "<flag><longName>Flag</longName><transmittable>0</transmittable><editorScale>100</editorScale><editAsPercentage>1</editAsPercentage><showDisplay>1</showDisplay><suffix> °</suffix><maxLen>16</maxLen></flag>",
            "</Params></ConfigParams>",
        );
        assert_eq!(minify_config_xml(input), expected);
    }

    #[test]
    fn minifies_qt_description_html_preserving_text_and_formatting() {
        let input = r"<Params><kp><description>&lt;!DOCTYPE HTML PUBLIC &quot;-//W3C//DTD HTML 4.0//EN&quot; &quot;http://www.w3.org/TR/REC-html40/strict.dtd&quot;&gt;
&lt;html&gt;&lt;head&gt;&lt;meta name=&quot;qrichtext&quot; content=&quot;1&quot; /&gt;&lt;style type=&quot;text/css&quot;&gt;
p, li { white-space: pre-wrap; }
&lt;/style&gt;&lt;/head&gt;&lt;body style=&quot; font-family:'Roboto'; font-weight:400;&quot;&gt;
&lt;p style=&quot; margin-top:0px;&quot;&gt;&lt;span style=&quot; font-weight:600; text-decoration: underline;&quot;&gt;Title&lt;/span&gt;&lt;/p&gt;
&lt;p style=&quot;-qt-paragraph-type:empty; margin-top:0px;&quot;&gt;&lt;br /&gt;&lt;/p&gt;
&lt;p style=&quot; margin-top:0px;&quot;&gt;From 20 -&amp;gt; 10 with &amp;quot;error&amp;quot;&lt;/p&gt;
&lt;ul style=&quot;margin-top:0px;&quot;&gt;&lt;li style=&quot; font-style:italic;&quot;&gt;Item&lt;/li&gt;&lt;/ul&gt;&lt;/body&gt;&lt;/html&gt;</description></kp></Params>";
        let expected = concat!(
            "<Params><kp><description>",
            "&lt;b&gt;&lt;u&gt;Title&lt;/u&gt;&lt;/b&gt;&lt;br&gt;&lt;br&gt;",
            "From 20 -&amp;gt; 10 with \"error\"&lt;br&gt;",
            "&lt;ul&gt;&lt;li&gt;&lt;i&gt;Item&lt;/i&gt;&lt;/li&gt;&lt;/ul&gt;",
            "</description></kp></Params>",
        );
        assert_eq!(minify_config_xml(input), expected);
    }

    #[test]
    fn collapses_empty_qt_description_to_self_closing_tag() {
        let input = r"<Params><name><description>&lt;!DOCTYPE HTML&gt;&lt;html&gt;&lt;body&gt;&lt;p style=&quot;-qt-paragraph-type:empty;&quot;&gt;&lt;br /&gt;&lt;/p&gt;&lt;/body&gt;&lt;/html&gt;</description></name></Params>";
        assert_eq!(
            minify_config_xml(input),
            "<Params><name><description/></name></Params>"
        );
    }

    #[test]
    fn preserves_plain_descriptions_and_self_closing_non_default_tags() {
        let input = "<Params><x><description>Simple &amp; clear</description><suffix/><cDefine/><valInt/></x></Params>";
        assert_eq!(
            minify_config_xml(input),
            "<Params><x><description>Simple &amp; clear</description><valInt/></x></Params>"
        );
    }

    #[test]
    fn preserves_nested_spans() {
        let input = r"<Params><x><description>&lt;body&gt;&lt;p&gt;&lt;span style=&quot; font-weight:600;&quot;&gt;Bold &lt;span style=&quot; font-style:italic;&quot;&gt;both&lt;/span&gt; bold&lt;/span&gt;&lt;/p&gt;&lt;/body&gt;</description></x></Params>";
        assert_eq!(
            minify_config_xml(input),
            "<Params><x><description>&lt;b&gt;Bold &lt;i&gt;both&lt;/i&gt; bold&lt;/b&gt;</description></x></Params>"
        );
    }
}
