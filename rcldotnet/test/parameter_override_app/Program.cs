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
using ROS2;

namespace RCLdotnetTests.ParameterOverrideApp
{
    // Helper for test_parameter_overrides.cs: Parameter overrides are read from
    // the command line arguments once per process in RCLdotnet.Init(), so the
    // tests start this program as a subprocess with different `--ros-args`.
    //
    // Prints one line per declared parameter to stdout:
    // - `<name>=<ParameterRecord.ToString()>` on success
    // - `<name>!<exception type name>` if DeclareParameter throws
    // - `done` as the last line, after all parameters were declared
    public static class Program
    {
        public const string NodeName = "parameter_override_test_node";

        public static int Main(string[] args)
        {
            RCLdotnet.Init();
            Node node = RCLdotnet.CreateNode(NodeName);

            Declare("string_param", () => node.DeclareParameter("string_param", "default"));
            Declare("integer_param", () => node.DeclareParameter("integer_param", 1L));
            Declare("double_param", () => node.DeclareParameter("double_param", 1.5));
            Declare("byte_array_param", () => node.DeclareParameter("byte_array_param", new byte[] { 1, 2 }));
            Declare("string_array_param", () => node.DeclareParameter("string_array_param", new[] { "a" }));

            Console.WriteLine("done");
            return 0;
        }

        private static void Declare(string name, Func<ParameterRecord> declare)
        {
            try
            {
                Console.WriteLine($"{name}={declare()}");
            }
            catch (Exception ex)
            {
                Console.WriteLine($"{name}!{ex.GetType().Name}");
            }
        }
    }
}
