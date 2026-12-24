plugins {
    alias(libs.plugins.android.application)
    alias(libs.plugins.kotlin.android)
    alias(libs.plugins.kotlin.compose)
    alias(libs.plugins.roborazzi)
}

// -PskipNative: nur Kotlin bauen/testen, ohne CMake/NDK (für Entwicklung an der Oberfläche)
val skipNative = providers.gradleProperty("skipNative").isPresent

android {
    namespace = "ch.scany"
    compileSdk = 36
    ndkVersion = "28.2.13676358"

    defaultConfig {
        applicationId = "ch.scany.app"
        minSdk = 28
        targetSdk = 36
        versionCode = 3
        versionName = "1.0.2"
        // -PscanyAbi=x86_64: nur für den Android-Emulator auf dem PC
        ndk { abiFilters += providers.gradleProperty("scanyAbi").orElse("arm64-v8a").get() }
        externalNativeBuild {
            cmake {
                arguments += listOf("-DANDROID_STL=c++_static", "-DCMAKE_BUILD_TYPE=Release")
                targets += "scany_jni"
            }
        }
    }

    // Signatur: Der Schlüssel liegt nicht im Repository (siehe docs/BUILD.md). Ohne Schlüssel wird mit dem
    // Debug-Schlüssel signiert, damit die APK in jedem Fall installierbar ist.
    val ks = System.getenv("SCANY_KEYSTORE")
    signingConfigs {
        if (ks != null) create("release") {
            storeFile = file(ks)
            storePassword = System.getenv("SCANY_KEYSTORE_PASSWORD")
            keyAlias = System.getenv("SCANY_KEY_ALIAS") ?: "scany"
            keyPassword = System.getenv("SCANY_KEYSTORE_PASSWORD")
        }
    }
    buildTypes {
        release {
            isMinifyEnabled = true
            isShrinkResources = true
            proguardFiles(getDefaultProguardFile("proguard-android-optimize.txt"), "proguard-rules.pro")
            signingConfig = signingConfigs.findByName("release") ?: signingConfigs.getByName("debug")
        }
    }
    compileOptions {
        sourceCompatibility = JavaVersion.VERSION_17
        targetCompatibility = JavaVersion.VERSION_17
    }
    buildFeatures { compose = true; buildConfig = true }
    if (!skipNative) externalNativeBuild {
        cmake {
            path = file("../core/CMakeLists.txt")
            version = "3.31.6"
        }
    }
    packaging { jniLibs { useLegacyPackaging = false } }
    testOptions {
        unitTests {
            isIncludeAndroidResources = true
            all { t ->
                t.maxHeapSize = "1536m"
                // Optionaler Spiegel für die Robolectric-Jars (-ProbolectricRepo=… oder ~/.gradle/gradle.properties)
                providers.gradleProperty("robolectricRepo").orNull?.let { t.systemProperty("robolectric.dependency.repo.url", it) }
                System.getenv("SCANY_HOST_LIB")?.let { t.systemProperty("java.library.path", it) }
                t.systemProperty("robolectric.graphicsMode", "NATIVE")
                t.systemProperty("robolectric.pixelCopyRenderMode", "hardware")
            }
        }
    }
    lint { checkReleaseBuilds = false }
}

roborazzi { outputDir.set(layout.projectDirectory.dir("src/test/screenshots")) }

kotlin { compilerOptions { jvmTarget.set(org.jetbrains.kotlin.gradle.dsl.JvmTarget.JVM_17) } }

dependencies {
    implementation(platform(libs.compose.bom))
    implementation(libs.compose.ui)
    implementation(libs.compose.material3)
    implementation(libs.compose.icons)
    implementation(libs.compose.tooling.preview)
    implementation(libs.core.ktx)
    implementation(libs.activity.compose)
    implementation(libs.lifecycle.viewmodel.compose)
    implementation(libs.lifecycle.runtime.compose)
    implementation(libs.navigation.compose)
    implementation(libs.coroutines)

    testImplementation(platform(libs.compose.bom))
    testImplementation(libs.junit)
    testImplementation(libs.robolectric)
    testImplementation(libs.roborazzi)
    testImplementation(libs.roborazzi.compose)
    testImplementation(libs.compose.ui.test)
    debugImplementation(libs.compose.ui.test.manifest)
}
