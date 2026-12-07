# Project-specific R8 rules. Release builds currently run without minification,
# so this file only documents the keeps that must be present before enabling it.
# 项目级 R8 规则。当前 release 未开启混淆，此文件仅预先记录开启前必须保留的项。

-keepattributes *Annotation*, InnerClasses, Signature

# kotlinx.serialization relies on generated serializers referenced via reflection.
# kotlinx.serialization 依赖通过反射引用的生成序列化器。
-keepclassmembers class **$$serializer {
    *;
}
-keepclasseswithmembers class * {
    kotlinx.serialization.KSerializer serializer(...);
}