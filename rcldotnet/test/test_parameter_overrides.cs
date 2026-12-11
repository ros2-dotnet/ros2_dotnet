/* Copyright 2026 Stefan Hoffmann <stefan.hoffmann@4am-robotics.com>
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using Xunit;

namespace RCLdotnetTests
{
    // Parameter overrides are read from the command line arguments once per
    // process in RCLdotnet.Init(), so these tests start the helper program in
    // test/parameter_override_app as a subprocess.
    public sealed class TestParameterOverrides
    {
        private const string AppName = "test_parameter_overrides_app";
        private const string NodeName = "parameter_override_test_node";
        private const string DoneMarker = "done";

        [Fact]
        public void TestDefaultValuesWithoutOverrides()
        {
            var output = RunApp();

            Assert.Equal("string_param (String): \"default\"", output["string_param"]);
            Assert.Equal("integer_param (Integer): 1", output["integer_param"]);
            Assert.Equal("double_param (Double): 1.5", output["double_param"]);
            Assert.Equal("byte_array_param (ByteArray): [1, 2]", output["byte_array_param"]);
            Assert.Equal("string_array_param (StringArray): [\"a\"]", output["string_array_param"]);
        }

        [Fact]
        public void TestOverridesFromArguments()
        {
            var output = RunApp("-p", "string_param:=hello", "-p", "integer_param:=5", "-p", "string_array_param:=[foo, bar]");

            Assert.Equal("string_param (String): \"hello\"", output["string_param"]);
            Assert.Equal("integer_param (Integer): 5", output["integer_param"]);
            Assert.Equal("string_array_param (StringArray): [\"foo\", \"bar\"]", output["string_array_param"]);
            Assert.Equal("double_param (Double): 1.5", output["double_param"]);
        }

        [Fact]
        public void TestOverrideWithWrongTypeThrows()
        {
            // An integer in YAML for a double parameter is a type mismatch as well.
            var output = RunApp("-p", "string_param:=5", "-p", "double_param:=10");

            Assert.Equal("!InvalidParameterTypeException", output["string_param"]);
            Assert.Equal("!InvalidParameterTypeException", output["double_param"]);
            Assert.Equal("integer_param (Integer): 1", output["integer_param"]);
        }

        [Fact]
        public void TestByteArrayUsesDefaultValue()
        {
            // rcl can't load byte arrays, this override is an integer array.
            var output = RunApp("-p", "byte_array_param:=[3, 4]");

            Assert.Equal("byte_array_param (ByteArray): [1, 2]", output["byte_array_param"]);
        }

        [Fact]
        public void TestNodeSpecificOverrideTakesPrecedence()
        {
            string paramsFile = Path.Combine(Path.GetTempPath(), $"rcldotnet_test_parameter_overrides_{Guid.NewGuid():N}.yaml");
            File.WriteAllText(paramsFile,
                "/**:\n" +
                "  ros__parameters:\n" +
                "    integer_param: 1000\n" +
                "    string_param: global\n" +
                $"/{NodeName}:\n" +
                "  ros__parameters:\n" +
                "    integer_param: 2000\n");

            try
            {
                var output = RunApp("--params-file", paramsFile);

                Assert.Equal("integer_param (Integer): 2000", output["integer_param"]);
                Assert.Equal("string_param (String): \"global\"", output["string_param"]);
            }
            finally
            {
                File.Delete(paramsFile);
            }
        }

        // Returns the output of the app per parameter name. Values are either
        // the ParameterRecord.ToString() or "!<exception type name>".
        private static Dictionary<string, string> RunApp(params string[] rosArgs)
        {
            var startInfo = new ProcessStartInfo
            {
                FileName = "dotnet",
                UseShellExecute = false,
                RedirectStandardOutput = true,
                RedirectStandardError = true,
            };

            startInfo.ArgumentList.Add(FindApp());
            startInfo.ArgumentList.Add("--ros-args");
            foreach (string arg in rosArgs)
            {
                startInfo.ArgumentList.Add(arg);
            }

            using (var process = Process.Start(startInfo))
            {
                // Read stderr asynchronously to avoid deadlocks on full buffers.
                var stderrTask = process.StandardError.ReadToEndAsync();
                string stdout = process.StandardOutput.ReadToEnd();

                Assert.True(process.WaitForExit(30000), "Parameter override test app didn't exit in time.");

                // TODO: Assert `process.ExitCode == 0` again. The app returns
                // from Main without destroying its node and without calling
                // RCLdotnet.Shutdown(), and the process sometimes crashes with
                // SIGSEGV (exit code 139) in a Fast DDS thread while exiting
                // (seen on rolling and lyrical). This is independent of the
                // parameter code. Until rcldotnet has an API to clean up
                // nodes and the context, only check that the app got to the
                // end of Main.
                string[] lines = stdout.Split('\n').Select(line => line.Trim()).Where(line => line.Length > 0).ToArray();
                Assert.True(lines.LastOrDefault() == DoneMarker,
                    $"Parameter override test app didn't finish (exit code {process.ExitCode}):\n{stdout}\n{stderrTask.Result}");

                var result = new Dictionary<string, string>();
                foreach (string line in lines)
                {
                    int separator = line.IndexOfAny(new[] { '=', '!' });
                    if (separator <= 0) continue;

                    string name = line.Substring(0, separator);
                    // "name=value" -> "value", "name!Exception" -> "!Exception"
                    result[name] = line[separator] == '='
                        ? line.Substring(separator + 1)
                        : line.Substring(separator);
                }

                return result;
            }
        }

        private static string FindApp()
        {
            // The app is built next to the test assembly, but the exact
            // subdirectory depends on the runtime identifier and whether it was
            // published, so search for it.
            string searchRoot = AppContext.BaseDirectory;

            string app = Directory
                .EnumerateFiles(searchRoot, AppName + ".dll", SearchOption.AllDirectories)
                .Where(path => File.Exists(Path.ChangeExtension(path, ".runtimeconfig.json")))
                .OrderByDescending(path => File.GetLastWriteTimeUtc(path))
                .FirstOrDefault();

            Assert.True(app != null, $"Couldn't find {AppName}.dll below {searchRoot}.");
            return app;
        }
    }
}
