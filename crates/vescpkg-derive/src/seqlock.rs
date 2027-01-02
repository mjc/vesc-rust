use proc_macro2::{Span, TokenStream};
use quote::quote;
use syn::spanned::Spanned;
use syn::{Data, DeriveInput, Fields, GenericParam, Ident, Path, Result};

use crate::common::default_crate_path;

struct SeqlockAttrs {
    crate_path: Path,
    inline: bool,
}

impl Default for SeqlockAttrs {
    fn default() -> Self {
        Self {
            crate_path: default_crate_path(),
            inline: false,
        }
    }
}

fn parse_container_attrs(input: &DeriveInput) -> Result<SeqlockAttrs> {
    let mut attrs = SeqlockAttrs::default();
    let mut seen_crate = false;

    for attr in &input.attrs {
        if !attr.path().is_ident("seqlock") {
            continue;
        }
        attr.parse_nested_meta(|meta| {
            if meta.path.is_ident("inline") {
                if attrs.inline {
                    return Err(meta.error("duplicate inline attribute"));
                }
                attrs.inline = true;
                Ok(())
            } else if meta.path.is_ident("crate") {
                if seen_crate {
                    return Err(meta.error("duplicate `crate` attribute"));
                }
                seen_crate = true;
                let value = meta.value()?;
                attrs.crate_path = value.parse::<Path>()?;
                Ok(())
            } else {
                Err(meta.error(
                    "unsupported `#[seqlock(...)]` attribute; expected `crate = ...` or `inline`",
                ))
            }
        })?;
    }

    Ok(attrs)
}

enum FieldAccess {
    Named(Ident),
    Index(syn::Index),
}

impl FieldAccess {
    fn tokens(&self) -> TokenStream {
        match self {
            Self::Named(ident) => quote!(#ident),
            Self::Index(index) => quote!(#index),
        }
    }
}

struct FieldViaSpec {
    via: syn::Type,
    encode: syn::Expr,
    decode: syn::Expr,
}

fn parse_field_attrs(field: &syn::Field) -> Result<Option<FieldViaSpec>> {
    let mut via: Option<syn::Type> = None;
    let mut encode: Option<syn::Expr> = None;
    let mut decode: Option<syn::Expr> = None;
    let mut first_attr_span: Option<Span> = None;

    for attr in &field.attrs {
        if !attr.path().is_ident("seqlock") {
            continue;
        }
        if first_attr_span.is_none() {
            first_attr_span = Some(attr.span());
        }
        attr.parse_nested_meta(|meta| {
            if meta.path.is_ident("via") {
                if via.is_some() {
                    return Err(meta.error("duplicate `via` attribute"));
                }
                via = Some(meta.value()?.parse::<syn::Type>()?);
                Ok(())
            } else if meta.path.is_ident("encode") {
                if encode.is_some() {
                    return Err(meta.error("duplicate `encode` attribute"));
                }
                encode = Some(meta.value()?.parse::<syn::Expr>()?);
                Ok(())
            } else if meta.path.is_ident("decode") {
                if decode.is_some() {
                    return Err(meta.error("duplicate `decode` attribute"));
                }
                decode = Some(meta.value()?.parse::<syn::Expr>()?);
                Ok(())
            } else {
                Err(meta.error(
                    "unsupported field `#[seqlock(...)]` attribute; expected `via = ...`, `encode = ...`, or `decode = ...`",
                ))
            }
        })?;
    }

    match (via, encode, decode) {
        (None, None, None) => Ok(None),
        (Some(via), Some(encode), Some(decode)) => Ok(Some(FieldViaSpec {
            via,
            encode,
            decode,
        })),
        _ => Err(syn::Error::new(
            first_attr_span.unwrap_or_else(|| field.span()),
            "`#[seqlock(via = ..., encode = ..., decode = ...)]` requires all three of `via`, `encode`, and `decode`",
        )),
    }
}

struct FieldSpec {
    access: FieldAccess,
    ty: syn::Type,
    via: Option<FieldViaSpec>,
}

impl FieldSpec {
    fn storage_ty(&self) -> &syn::Type {
        match &self.via {
            Some(spec) => &spec.via,
            None => &self.ty,
        }
    }
}

fn collect_fields(fields: &Fields) -> Result<Vec<FieldSpec>> {
    match fields {
        Fields::Named(named) => {
            let mut out = Vec::with_capacity(named.named.len());
            for field in &named.named {
                let via = parse_field_attrs(field)?;
                if let Some(ident) = field.ident.clone() {
                    out.push(FieldSpec {
                        access: FieldAccess::Named(ident),
                        ty: field.ty.clone(),
                        via,
                    });
                }
            }
            Ok(out)
        }
        Fields::Unnamed(unnamed) => {
            let mut out = Vec::with_capacity(unnamed.unnamed.len());
            for (idx, field) in unnamed.unnamed.iter().enumerate() {
                let via = parse_field_attrs(field)?;
                out.push(FieldSpec {
                    access: FieldAccess::Index(syn::Index::from(idx)),
                    ty: field.ty.clone(),
                    via,
                });
            }
            Ok(out)
        }
        Fields::Unit => Ok(Vec::new()),
    }
}

fn storage_type_tree(fields: &[FieldSpec], crate_path: &Path) -> TokenStream {
    match fields {
        [] => quote!(()),
        [only] => {
            let ty = only.storage_ty();
            quote!(<#ty as #crate_path::SeqlockField>::Storage)
        }
        slice => {
            let mid = slice.len() / 2;
            let (left, right) = slice.split_at(mid);
            let left_ty = storage_type_tree(left, crate_path);
            let right_ty = storage_type_tree(right, crate_path);
            quote!(#crate_path::SeqlockPair<#left_ty, #right_ty>)
        }
    }
}

fn new_storage_tree(
    fields: &[FieldSpec],
    crate_path: &Path,
    initial: &Ident,
    raw_ident: &Ident,
) -> TokenStream {
    match fields {
        [] => quote!(),
        [only] => {
            let access = only.access.tokens();
            if let Some(spec) = &only.via {
                let via_ty = &spec.via;
                let encode_expr = &spec.encode;
                quote!({
                    let #raw_ident: #via_ty = (#encode_expr)(#initial.#access);
                    <#via_ty as #crate_path::SeqlockField>::new_storage(&#raw_ident)
                })
            } else {
                let ty = &only.ty;
                quote!(<#ty as #crate_path::SeqlockField>::new_storage(&#initial.#access))
            }
        }
        slice => {
            let mid = slice.len() / 2;
            let (left, right) = slice.split_at(mid);
            let left_expr = new_storage_tree(left, crate_path, initial, raw_ident);
            let right_expr = new_storage_tree(right, crate_path, initial, raw_ident);
            quote!(#crate_path::SeqlockPair { first: #left_expr, second: #right_expr })
        }
    }
}

fn store_relaxed_tree(
    fields: &[FieldSpec],
    crate_path: &Path,
    storage_expr: &TokenStream,
    value: &Ident,
    raw_ident: &Ident,
) -> TokenStream {
    match fields {
        [] => quote!(),
        [only] => {
            let access = only.access.tokens();
            if let Some(spec) = &only.via {
                let via_ty = &spec.via;
                let encode_expr = &spec.encode;
                quote!({
                    let #raw_ident: #via_ty = (#encode_expr)(#value.#access);
                    <#via_ty as #crate_path::SeqlockField>::store_relaxed(#storage_expr, &#raw_ident);
                })
            } else {
                let ty = &only.ty;
                quote!(<#ty as #crate_path::SeqlockField>::store_relaxed(#storage_expr, &#value.#access);)
            }
        }
        slice => {
            let mid = slice.len() / 2;
            let (left, right) = slice.split_at(mid);
            let first_ref = quote!(&(#storage_expr).first);
            let second_ref = quote!(&(#storage_expr).second);
            let left_stmt = store_relaxed_tree(left, crate_path, &first_ref, value, raw_ident);
            let right_stmt = store_relaxed_tree(right, crate_path, &second_ref, value, raw_ident);
            quote!(#left_stmt #right_stmt)
        }
    }
}

fn should_hoist_load(field: &FieldSpec) -> bool {
    if field.via.is_some() {
        return true;
    }
    let syn::Type::Path(type_path) = &field.ty else {
        return false;
    };
    if type_path.qself.is_some() {
        return false;
    }
    let Some(last) = type_path.path.segments.last() else {
        return false;
    };
    let ident = &last.ident;
    ident == "Ratio"
        || ident == "SignedRatio"
        || ident == "Percent"
        || ident == "MotorTorqueConstant"
        || ident == "Option"
}

fn load_fields_tree(
    fields: &[FieldSpec],
    crate_path: &Path,
    storage_expr: &TokenStream,
    hoist: bool,
    hoisted: &mut Vec<TokenStream>,
    inits: &mut Vec<TokenStream>,
) {
    match fields {
        [] => {}
        [only] => {
            let access = only.access.tokens();
            let expr = if let Some(spec) = &only.via {
                let via_ty = &spec.via;
                let decode_expr = &spec.decode;
                quote!((#decode_expr)(<#via_ty as #crate_path::SeqlockField>::load_relaxed(#storage_expr)))
            } else {
                let ty = &only.ty;
                quote!(<#ty as #crate_path::SeqlockField>::load_relaxed(#storage_expr))
            };
            if hoist && should_hoist_load(only) {
                let local_ident =
                    Ident::new(&format!("__vesc_f_{}", hoisted.len()), Span::mixed_site());
                hoisted.push(quote!(let #local_ident = #expr;));
                inits.push(quote!(#access: #local_ident));
            } else {
                inits.push(quote!(#access: #expr));
            }
        }
        slice => {
            let mid = slice.len() / 2;
            let (left, right) = slice.split_at(mid);
            let first_ref = quote!(&(#storage_expr).first);
            let second_ref = quote!(&(#storage_expr).second);
            load_fields_tree(left, crate_path, &first_ref, hoist, hoisted, inits);
            load_fields_tree(right, crate_path, &second_ref, hoist, hoisted, inits);
        }
    }
}

fn load_field_inits_tree(
    fields: &[FieldSpec],
    crate_path: &Path,
    storage_expr: &TokenStream,
    inits: &mut Vec<TokenStream>,
) {
    match fields {
        [] => {}
        [only] => {
            let access = only.access.tokens();
            let ty = &only.ty;
            let expr = if let Some(spec) = &only.via {
                let via_ty = &spec.via;
                let decode_expr = &spec.decode;
                quote!((#decode_expr)(<#via_ty as #crate_path::SeqlockField>::load_relaxed(#storage_expr)))
            } else {
                quote!(#crate_path::__macro_support::seqlock_load_field_init::<#ty>(#storage_expr))
            };
            inits.push(quote!(#access: #expr));
        }
        slice => {
            let mid = slice.len() / 2;
            let (left, right) = slice.split_at(mid);
            let first_ref = quote!(&(#storage_expr).first);
            let second_ref = quote!(&(#storage_expr).second);
            load_field_inits_tree(left, crate_path, &first_ref, inits);
            load_field_inits_tree(right, crate_path, &second_ref, inits);
        }
    }
}

fn add_trait_bounds(
    generics: &syn::Generics,
    crate_path: &Path,
    trait_ident: &str,
) -> syn::Generics {
    let mut bounded = generics.clone();
    let trait_name = Ident::new(trait_ident, Span::call_site());
    for param in &mut bounded.params {
        if let GenericParam::Type(type_param) = param {
            type_param
                .bounds
                .push(syn::parse_quote!(#crate_path::#trait_name));
        }
    }
    bounded
}

fn expand_struct(
    input: &DeriveInput,
    fields: &Fields,
    attrs: &SeqlockAttrs,
) -> Result<TokenStream> {
    let name = &input.ident;
    let crate_path = &attrs.crate_path;
    let field_specs = collect_fields(fields)?;

    let storage_ty = storage_type_tree(&field_specs, crate_path);
    let initial_ident = Ident::new("__vesc_initial", Span::mixed_site());
    let storage_ident = Ident::new("__vesc_storage", Span::mixed_site());
    let value_ident = Ident::new("__vesc_value", Span::mixed_site());
    let raw_ident = Ident::new("__vescpkg_raw", Span::mixed_site());

    let new_storage_body = new_storage_tree(&field_specs, crate_path, &initial_ident, &raw_ident);
    let storage_ref = quote!(#storage_ident);
    let store_relaxed_body = store_relaxed_tree(
        &field_specs,
        crate_path,
        &storage_ref,
        &value_ident,
        &raw_ident,
    );

    let load_relaxed_body = match fields {
        Fields::Unit => quote!(Self),
        Fields::Named(_) | Fields::Unnamed(_) => {
            let hoist = field_specs.len() > 1;
            let mut hoisted = Vec::new();
            let mut inits = Vec::with_capacity(field_specs.len());
            load_fields_tree(
                &field_specs,
                crate_path,
                &storage_ref,
                hoist,
                &mut hoisted,
                &mut inits,
            );
            if hoisted.is_empty() {
                quote!(Self { #(#inits,)* })
            } else {
                quote!(#(#hoisted)* Self { #(#inits,)* })
            }
        }
    };

    let field_generics = add_trait_bounds(&input.generics, crate_path, "SeqlockField");
    let (impl_generics, ty_generics, where_clause) = field_generics.split_for_impl();

    let inline_attr = if attrs.inline {
        quote!(#[cfg_attr(target_arch = "arm", inline(always))])
    } else if field_specs.len() >= 4 {
        quote!(#[cfg_attr(target_arch = "arm", inline(never))])
    } else {
        quote!(#[inline])
    };

    let load_methods = if matches!(fields, Fields::Named(_)) && !field_specs.is_empty() {
        let mut field_inits = Vec::with_capacity(field_specs.len());
        load_field_inits_tree(&field_specs, crate_path, &storage_ref, &mut field_inits);
        quote! {
            #[inline]
            fn load_relaxed(#storage_ident: &Self::Storage) -> Self {
                #crate_path::__macro_support::seqlock_load_via_into::<Self>(#storage_ident)
            }

            #inline_attr
            fn load_relaxed_into<'__vesc_slot>(
                #storage_ident: &Self::Storage,
                __vesc_dst: #crate_path::pin_init::PinUninit<'__vesc_slot, Self>,
            ) -> #crate_path::pin_init::InitOk<'__vesc_slot, Self> {
                #crate_path::__macro_support::seqlock_run_init_into(
                    #crate_path::init_in_place!(Self {
                        #(#field_inits,)*
                    }),
                    __vesc_dst,
                )
            }
        }
    } else {
        quote! {
            #inline_attr
            fn load_relaxed(#storage_ident: &Self::Storage) -> Self {
                #load_relaxed_body
            }
        }
    };

    let field_impl = quote! {
        impl #impl_generics #crate_path::SeqlockField for #name #ty_generics #where_clause {
            type Storage = #storage_ty;

            #[inline]
            fn new_storage(#initial_ident: &Self) -> Self::Storage {
                #new_storage_body
            }

            #inline_attr
            fn store_relaxed(#storage_ident: &Self::Storage, #value_ident: &Self) {
                #store_relaxed_body
            }

            #load_methods
        }
    };

    Ok(field_impl)
}

fn enum_payloads<'a>(
    data_enum: &'a syn::DataEnum,
    crate_path: &Path,
    generics: &mut syn::Generics,
) -> Result<Vec<&'a syn::Type>> {
    let mut payloads = Vec::new();
    for variant in &data_enum.variants {
        for attr in &variant.attrs {
            if attr.path().is_ident("seqlock") {
                return Err(syn::Error::new(
                    attr.span(),
                    "unsupported seqlock variant attribute",
                ));
            }
        }
        match &variant.fields {
            Fields::Unit => {}
            Fields::Unnamed(fields) if fields.unnamed.len() == 1 => {
                let field = &fields.unnamed[0];
                if parse_field_attrs(field)?.is_some() {
                    return Err(syn::Error::new(
                        field.span(),
                        "use via on a payload struct field",
                    ));
                }
                let ty = &field.ty;
                generics
                    .make_where_clause()
                    .predicates
                    .push(syn::parse_quote!(
                        #ty: #crate_path::SeqlockField + ::core::default::Default
                    ));
                payloads.push(ty);
            }
            _ => {
                return Err(syn::Error::new(
                    variant.span(),
                    "use a unit variant or one tuple payload",
                ));
            }
        }
    }

    Ok(payloads)
}

fn expand_enum(
    input: &DeriveInput,
    data_enum: &syn::DataEnum,
    attrs: &SeqlockAttrs,
) -> Result<TokenStream> {
    let name = &input.ident;
    let crate_path = &attrs.crate_path;
    let Some(first) = data_enum.variants.first() else {
        return Err(syn::Error::new(
            name.span(),
            "SeqlockField requires at least one variant",
        ));
    };
    if !matches!(first.fields, Fields::Unit) {
        return Err(syn::Error::new(
            first.span(),
            "the first variant must be a unit variant for invalid tags",
        ));
    }

    let mut generics = input.generics.clone();
    let payloads = enum_payloads(data_enum, crate_path, &mut generics)?;
    let mut slots = Vec::new();
    let (storage, init, tag_slot) = if payloads.is_empty() {
        (
            quote!(::core::sync::atomic::AtomicU8),
            quote!(::core::sync::atomic::AtomicU8::new(0)),
            quote!(storage),
        )
    } else {
        let (ty, init) = payload_tree(&payloads, crate_path, quote!(storage.second), &mut slots);
        (
            quote!(#crate_path::SeqlockPair<::core::sync::atomic::AtomicU8, #ty>),
            quote!(#crate_path::SeqlockPair { first: ::core::sync::atomic::AtomicU8::new(0), second: #init }),
            quote!(storage.first),
        )
    };
    let mut slots = payloads.into_iter().zip(slots);
    let mut stores = Vec::new();
    let mut loads = Vec::new();
    for (index, variant) in data_enum.variants.iter().enumerate() {
        let tag = u8::try_from(index).map_err(|_| {
            syn::Error::new(
                variant.span(),
                "SeqlockField supports at most 256 enum variants",
            )
        })?;
        let id = &variant.ident;
        if matches!(variant.fields, Fields::Unnamed(_)) {
            let (ty, slot) = slots.next().expect("one storage slot per payload");
            stores.push(quote!(Self::#id(payload) => {
                <#ty as #crate_path::SeqlockField>::store_relaxed(&#slot, payload);
                #tag
            }));
            loads.push(
                quote!(#tag => Self::#id(<#ty as #crate_path::SeqlockField>::load_relaxed(&#slot))),
            );
        } else {
            stores.push(quote!(Self::#id => #tag));
            if index != 0 {
                loads.push(quote!(#tag => Self::#id));
            }
        }
    }
    let fallback = &first.ident;
    let (impl_generics, ty_generics, where_clause) = generics.split_for_impl();
    Ok(quote! {
        impl #impl_generics #crate_path::SeqlockField for #name #ty_generics #where_clause {
            type Storage = #storage;

            #[inline]
            fn new_storage(initial: &Self) -> Self::Storage {
                let storage = #init;
                <Self as #crate_path::SeqlockField>::store_relaxed(&storage, initial);
                storage
            }

            #[inline]
            fn store_relaxed(storage: &Self::Storage, value: &Self) {
                let tag = match value { #(#stores,)* };
                #tag_slot.store(tag, ::core::sync::atomic::Ordering::Relaxed);
            }

            #[inline]
            fn load_relaxed(storage: &Self::Storage) -> Self {
                match #tag_slot.load(::core::sync::atomic::Ordering::Relaxed) {
                    #(#loads,)*
                    _ => Self::#fallback,
                }
            }
        }
    })
}

// Separate, initialized atomic slots keep all reads valid even while a writer
// changes variants. The enclosing seqlock rejects overlapping snapshots.
fn payload_tree(
    types: &[&syn::Type],
    path: &Path,
    slot: TokenStream,
    slots: &mut Vec<TokenStream>,
) -> (TokenStream, TokenStream) {
    if types.is_empty() {
        return (quote!(()), quote!(()));
    }
    if let [ty] = types {
        slots.push(slot);
        return (
            quote!(<#ty as #path::SeqlockField>::Storage),
            quote!(<#ty as #path::SeqlockField>::new_storage(&::core::default::Default::default())),
        );
    }
    let (left, right) = types.split_at(types.len() / 2);
    let (a, first) = payload_tree(left, path, quote!(#slot.first), slots);
    let (b, second) = payload_tree(right, path, quote!(#slot.second), slots);
    (
        quote!(#path::SeqlockPair<#a, #b>),
        quote!(#path::SeqlockPair { first: #first, second: #second }),
    )
}

pub(crate) fn expand(input: &DeriveInput) -> Result<TokenStream> {
    let attrs = parse_container_attrs(input)?;

    match &input.data {
        Data::Struct(data_struct) => expand_struct(input, &data_struct.fields, &attrs),
        Data::Enum(_) if attrs.inline => Err(syn::Error::new(
            input.ident.span(),
            "seqlock inline applies only to structs",
        )),
        Data::Enum(data_enum) => expand_enum(input, data_enum, &attrs),
        Data::Union(data_union) => Err(syn::Error::new(
            data_union.union_token.span(),
            "`#[derive(SeqlockField)]` does not support unions",
        )),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn enum_requires_a_unit_fallback_and_single_field_payloads() {
        for input in [
            syn::parse_quote!(
                enum Empty {}
            ),
            syn::parse_quote!(
                enum NoFallback {
                    First(u32),
                    Second,
                }
            ),
            syn::parse_quote!(
                enum Multiple {
                    First,
                    Second(u32, u8),
                }
            ),
            syn::parse_quote!(
                enum Named {
                    First,
                    Second { value: u16 },
                }
            ),
            syn::parse_quote!(
                enum Attr {
                    First,
                    Second(#[seqlock(via = u8, encode = enc, decode = dec)] u8),
                }
            ),
        ] {
            assert!(expand(&input).is_err());
        }
    }

    #[test]
    fn named_struct_generates_in_place_load_relaxed_into_without_unsafe() {
        let input: DeriveInput = syn::parse_quote! {
            struct Sample {
                a: u32,
                ratio: vescpkg_rs::Ratio,
                #[seqlock(via = u8, encode = encode_tag, decode = decode_tag)]
                tag: Tag,
                angle: Angle,
            }
        };
        let output = expand(&input).expect("expand succeeds").to_string();
        assert!(output.contains("fn load_relaxed_into"));
        assert!(output.contains("seqlock_run_init_into"));
        assert!(output.contains("init_in_place ! (Self {"));
        assert!(output.contains(
            "a : :: vescpkg_rs :: __macro_support :: seqlock_load_field_init :: < u32 >"
        ));
        assert!(output.contains(
            "ratio : :: vescpkg_rs :: __macro_support :: seqlock_load_field_init :: < vescpkg_rs :: Ratio >"
        ));
        assert!(output.contains(
            "tag : (decode_tag) (< u8 as :: vescpkg_rs :: SeqlockField > :: load_relaxed"
        ));
        assert!(output.contains("seqlock_load_via_into :: < Self >"));
        assert!(!output.contains("unsafe"));
    }

    #[test]
    fn tuple_struct_hoists_calling_and_via_fields_before_struct_literal() {
        let input: DeriveInput = syn::parse_quote! {
            struct TupleSample(
                u32,
                vescpkg_rs::Ratio,
                #[seqlock(via = u8, encode = encode_tag, decode = decode_tag)] Tag,
            );
        };
        let output = expand(&input).expect("expand succeeds").to_string();
        let let_ratio = output
            .find("let __vesc_f_0 =")
            .expect("ratio hoisted to __vesc_f_0");
        let let_tag = output
            .find("let __vesc_f_1 =")
            .expect("via field hoisted to __vesc_f_1");
        let self_lit = output.rfind("Self {").expect("struct literal emitted");
        assert!(let_ratio < let_tag);
        assert!(let_tag < self_lit);
        assert!(output.contains("1 : __vesc_f_0"));
        assert!(output.contains("2 : __vesc_f_1"));
        assert!(!output.contains("__vesc_f_2"));
        assert!(!output.contains("unsafe"));
    }

    #[test]
    fn single_field_struct_skips_hoisting() {
        let input: DeriveInput = syn::parse_quote! {
            struct Wrapper(Option<u32>);
        };
        let output = expand(&input).expect("expand succeeds").to_string();
        assert!(!output.contains("__vesc_f_0"));
        assert!(output.contains("Self { 0 : < Option < u32 > as"));
    }
}
