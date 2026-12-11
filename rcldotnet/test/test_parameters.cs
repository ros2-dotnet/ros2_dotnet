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
using System.Linq;
using rcl_interfaces.msg;
using rcl_interfaces.srv;
using ROS2;
using Xunit;

// `using ROS2;` and `using rcl_interfaces.msg;` together must not result in
// ambiguous references for the parameter types.
namespace RCLdotnetTests
{
    public sealed class TestParameters
    {
        private static int _nodeCounter;

        private static Node CreateNode()
        {
            RCLdotnet.Init();
            int id = System.Threading.Interlocked.Increment(ref _nodeCounter);
            return RCLdotnet.CreateNode($"test_parameters_node_{id}");
        }

        [Fact]
        public void TestDeclareAndGetParameters()
        {
            var node = CreateNode();

            Assert.True(node.DeclareParameter("bool", true).GetBool());
            Assert.Equal(42L, node.DeclareParameter("integer", 42L).GetInteger());
            Assert.Equal(4.2, node.DeclareParameter("double", 4.2).GetDouble());
            Assert.Equal("text", node.DeclareParameter("string", "text").GetString());
            Assert.Equal(new byte[] { 1, 2 }, node.DeclareParameter("byte_array", new byte[] { 1, 2 }).GetByteArray());
            Assert.Equal(new[] { true, false }, node.DeclareParameter("bool_array", new[] { true, false }).GetBoolArray());
            Assert.Equal(new[] { 1L, 2L }, node.DeclareParameter("integer_array", new[] { 1L, 2L }).GetIntegerArray());
            Assert.Equal(new[] { 1.5, 2.5 }, node.DeclareParameter("double_array", new[] { 1.5, 2.5 }).GetDoubleArray());
            Assert.Equal(new[] { "a", "b" }, node.DeclareParameter("string_array", new[] { "a", "b" }).GetStringArray());

            Assert.True(node.HasParameter("integer"));
            Assert.Equal(ParameterRecord.Create("integer", 42L), node.GetParameter("integer"));

            IReadOnlyList<ParameterRecord> parameters = node.GetParameters(new[] { "string", "double" });
            Assert.Equal(new[] { ParameterRecord.Create("string", "text"), ParameterRecord.Create("double", 4.2) }, parameters);
        }

        [Fact]
        public void TestUseSimTimeIsDeclared()
        {
            var node = CreateNode();

            Assert.True(node.HasParameter("use_sim_time"));
            Assert.False(node.GetParameter("use_sim_time").GetBool());
        }

        [Fact]
        public void TestDeclareTwiceThrows()
        {
            var node = CreateNode();
            node.DeclareParameter("param", 1L);

            var exception = Assert.Throws<ParameterAlreadyDeclaredException>(() => node.DeclareParameter("param", 2L));
            Assert.Equal("param", exception.ParameterName);
            Assert.Equal(1L, node.GetParameter("param").GetInteger());
        }

        [Fact]
        public void TestDeclareWithEmptyNameThrows()
        {
            var node = CreateNode();

            Assert.Throws<ArgumentException>(() => node.DeclareParameter("", 1L));
            Assert.Throws<ArgumentNullException>(() => node.DeclareParameter(null, 1L));
            Assert.False(node.HasParameter(""));
        }

        [Fact]
        public void TestDeclareWithNullDefaultValueThrows()
        {
            var node = CreateNode();

            Assert.Throws<ArgumentNullException>(() => node.DeclareParameter("string", (string)null));
            Assert.Throws<ArgumentNullException>(() => node.DeclareParameter("strings", (IEnumerable<string>)null));
            Assert.Throws<ArgumentException>(() => node.DeclareParameter("strings", new string[] { "a", null }));
            Assert.False(node.HasParameter("string"));
            Assert.False(node.HasParameter("strings"));
        }

        [Fact]
        public void TestGetUndeclaredThrows()
        {
            var node = CreateNode();

            var exception = Assert.Throws<ParameterNotDeclaredException>(() => node.GetParameter("unknown"));
            Assert.Equal("unknown", exception.ParameterName);
            Assert.Throws<ParameterNotDeclaredException>(() => node.GetParameters(new[] { "use_sim_time", "unknown" }));
        }

        [Fact]
        public void TestUndeclareParameter()
        {
            var node = CreateNode();
            node.DeclareParameter("param", 1L);
            node.DeclareParameter("read_only", 1L, new ParameterDescriptor { ReadOnly = true });

            node.UndeclareParameter("param");
            Assert.False(node.HasParameter("param"));

            Assert.Throws<ParameterNotDeclaredException>(() => node.UndeclareParameter("param"));
            var exception = Assert.Throws<ParameterImmutableException>(() => node.UndeclareParameter("read_only"));
            Assert.Equal("read_only", exception.ParameterName);
            Assert.True(node.HasParameter("read_only"));
        }

        [Fact]
        public void TestDescriptorIsCopiedAndNameAndTypeAreOverwritten()
        {
            var node = CreateNode();
            var descriptor = new ParameterDescriptor { Name = "other", Type = ParameterType.PARAMETER_STRING, ReadOnly = true };
            node.DeclareParameter("param", 1L, descriptor);

            // Changing the descriptor after declaration has no effect.
            descriptor.ReadOnly = false;

            Assert.Throws<ParameterImmutableException>(() => node.SetParameter(ParameterRecord.Create("param", 2L)));
            Assert.Equal("other", descriptor.Name);
        }

        [Fact]
        public void TestSetParameter()
        {
            var node = CreateNode();
            node.DeclareParameter("param", 1L);
            node.DeclareParameter("read_only", 1L, new ParameterDescriptor { ReadOnly = true });

            node.SetParameter(ParameterRecord.Create("param", 2L));
            Assert.Equal(2L, node.GetParameter("param").GetInteger());

            var typeMismatch = Assert.Throws<InvalidParameterTypeException>(() => node.SetParameter(ParameterRecord.Create("param", 2.0)));
            Assert.Equal("param", typeMismatch.ParameterName);
            Assert.Equal("Wrong parameter type, parameter \"param\" is of type Integer, setting it to Double is not allowed!", typeMismatch.Message);
            Assert.Equal(2L, node.GetParameter("param").GetInteger());

            var readOnly = Assert.Throws<ParameterImmutableException>(() => node.SetParameter(ParameterRecord.Create("read_only", 2L)));
            Assert.Equal("read_only", readOnly.ParameterName);
            Assert.Equal("Parameter \"read_only\" cannot be set because it is read-only!", readOnly.Message);
            Assert.Equal(1L, node.GetParameter("read_only").GetInteger());

            var notDeclared = Assert.Throws<ParameterNotDeclaredException>(() => node.SetParameter(ParameterRecord.Create("unknown", 1L)));
            Assert.Equal("unknown", notDeclared.ParameterName);
        }

        [Fact]
        public void TestSetParameterToNotSetFails()
        {
            var node = CreateNode();
            node.DeclareParameter("param", 1L);

            var exception = Assert.Throws<InvalidParameterTypeException>(() => node.SetParameter(ParameterRecord.CreateNotSet("param")));

            Assert.Contains("NOT_SET", exception.Message);
            Assert.True(node.HasParameter("param"));
            Assert.Equal(1L, node.GetParameter("param").GetInteger());
        }

        [Fact]
        public void TestSetParameters()
        {
            var node = CreateNode();
            node.DeclareParameter("a", 1L);
            node.DeclareParameter("b", 1L);

            node.SetParameters(new[]
            {
                ParameterRecord.Create("a", 2L),
                ParameterRecord.Create("b", 3L),
            });

            Assert.Equal(2L, node.GetParameter("a").GetInteger());
            Assert.Equal(3L, node.GetParameter("b").GetInteger());
        }

        [Fact]
        public void TestSetParametersSetsValidParametersAndAggregatesFailures()
        {
            var node = CreateNode();
            node.DeclareParameter("a", 1L);
            node.DeclareParameter("b", 1L);
            node.DeclareParameter("c", 1L);

            var exception = Assert.Throws<AggregateException>(() => node.SetParameters(new[]
            {
                ParameterRecord.Create("b", "wrong type"),
                ParameterRecord.Create("unknown", 1L),
                ParameterRecord.Create("a", 2L),
                ParameterRecord.Create("c", 3L),
            }));

            Assert.Equal(2, exception.InnerExceptions.Count);
            Assert.Equal("b", Assert.IsType<InvalidParameterTypeException>(exception.InnerExceptions[0]).ParameterName);
            Assert.Equal("unknown", Assert.IsType<ParameterNotDeclaredException>(exception.InnerExceptions[1]).ParameterName);
            Assert.Equal(2L, node.GetParameter("a").GetInteger());
            Assert.Equal(1L, node.GetParameter("b").GetInteger());
            Assert.Equal(3L, node.GetParameter("c").GetInteger());
        }

        [Fact]
        public void TestSetParametersWithNullSetsNothing()
        {
            var node = CreateNode();
            node.DeclareParameter("a", 1L);

            Assert.Throws<ArgumentException>(() => node.SetParameters(new[] { ParameterRecord.Create("a", 2L), null }));
            Assert.Equal(1L, node.GetParameter("a").GetInteger());
        }

        [Fact]
        public void TestSetParametersAtomically()
        {
            var node = CreateNode();
            node.DeclareParameter("a", 1L);
            node.DeclareParameter("b", 1L);

            Assert.Throws<InvalidParameterTypeException>(() => node.SetParametersAtomically(new[]
            {
                ParameterRecord.Create("a", 2L),
                ParameterRecord.Create("b", "wrong type"),
            }));

            Assert.Equal(1L, node.GetParameter("a").GetInteger());

            node.SetParametersAtomically(new[]
            {
                ParameterRecord.Create("a", 2L),
                ParameterRecord.Create("b", 3L),
            });

            Assert.Equal(2L, node.GetParameter("a").GetInteger());
            Assert.Equal(3L, node.GetParameter("b").GetInteger());
        }

        [Fact]
        public void TestSetParametersAtomicallyChecksUndeclaredFirst()
        {
            var node = CreateNode();
            node.DeclareParameter("read_only", 1L, new ParameterDescriptor { ReadOnly = true });

            // The exception doesn't depend on the order of the parameters.
            Assert.Throws<ParameterNotDeclaredException>(() => node.SetParametersAtomically(new[]
            {
                ParameterRecord.Create("read_only", 2L),
                ParameterRecord.Create("unknown", 1L),
            }));
        }

        [Fact]
        public void TestSetParametersAtomicallyWithEmptyListSucceeds()
        {
            var node = CreateNode();

            node.SetParametersAtomically(Enumerable.Empty<ParameterRecord>());
        }

        [Fact]
        public void TestPostSetParametersCallback()
        {
            var node = CreateNode();
            var received = new List<IReadOnlyList<ParameterRecord>>();

            IDisposable registration = node.AddPostSetParametersCallback(parameters => received.Add(parameters));

            node.DeclareParameter("param", 1L);
            node.SetParameter(ParameterRecord.Create("param", 2L));
            Assert.Throws<InvalidParameterTypeException>(() => node.SetParameter(ParameterRecord.Create("param", "wrong type")));

            Assert.Equal(2, received.Count);
            Assert.Equal(new[] { ParameterRecord.Create("param", 1L) }, received[0]);
            Assert.Equal(new[] { ParameterRecord.Create("param", 2L) }, received[1]);
            Assert.Throws<NotSupportedException>(() => ((IList<ParameterRecord>)received[1]).Clear());

            registration.Dispose();
            node.SetParameter(ParameterRecord.Create("param", 3L));

            Assert.Equal(2, received.Count);
        }

        [Fact]
        public void TestListParameters()
        {
            var node = CreateNode();
            node.DeclareParameter("a", 1L);
            node.DeclareParameter("a.b", 1L);
            node.DeclareParameter("a.b.c", 1L);
            node.DeclareParameter("x", 1L);

            ListParametersResult all = node.ListParameters(Enumerable.Empty<string>(), (int)ListParameters_Request.DEPTH_RECURSIVE);
            Assert.Equal(new[] { "a", "a.b", "a.b.c", "use_sim_time", "x" }, all.Names.OrderBy(name => name, StringComparer.Ordinal));
            Assert.Equal(new[] { "a", "a.b" }, all.Prefixes.OrderBy(prefix => prefix, StringComparer.Ordinal));

            ListParametersResult topLevel = node.ListParameters(Enumerable.Empty<string>(), 1);
            Assert.Equal(new[] { "a", "use_sim_time", "x" }, topLevel.Names.OrderBy(name => name, StringComparer.Ordinal));

            ListParametersResult prefixDepth1 = node.ListParameters(new[] { "a" }, 1);
            Assert.Equal(new[] { "a", "a.b" }, prefixDepth1.Names.OrderBy(name => name, StringComparer.Ordinal));

            ListParametersResult prefixRecursive = node.ListParameters(new[] { "a" }, (int)ListParameters_Request.DEPTH_RECURSIVE);
            Assert.Equal(new[] { "a", "a.b", "a.b.c" }, prefixRecursive.Names.OrderBy(name => name, StringComparer.Ordinal));

            Assert.Throws<ArgumentOutOfRangeException>(() => node.ListParameters(Enumerable.Empty<string>(), -1));
        }

        [Fact]
        public void TestSetParametersServiceIgnoresCallbackExceptions()
        {
            var node = CreateNode();
            var clientNode = CreateNode();
            node.DeclareParameter("param", 1L);
            node.AddPostSetParametersCallback(parameters => throw new InvalidOperationException("callback failed"));

            var client = clientNode.CreateClient<SetParameters, SetParameters_Request, SetParameters_Response>($"/{node.Name}/set_parameters");

            var request = new SetParameters_Request();
            request.Parameters.Add(ParameterRecord.Create("param", 2L).ToMessage());
            request.Parameters.Add(ParameterRecord.Create("param", "wrong type").ToMessage());

            var task = client.SendRequestAsync(request);
            for (int i = 0; i < 50 && !task.IsCompleted; i++)
            {
                RCLdotnet.SpinOnce(node, 100);
                RCLdotnet.SpinOnce(clientNode, 100);
            }

            Assert.True(task.IsCompleted);
            SetParameters_Response response = task.Result;
            Assert.Equal(2, response.Results.Count);
            Assert.True(response.Results[0].Successful);
            Assert.False(response.Results[1].Successful);
            Assert.Equal("Wrong parameter type, parameter \"param\" is of type Integer, setting it to String is not allowed!", response.Results[1].Reason);
            Assert.Equal(2L, node.GetParameter("param").GetInteger());
        }
    }

    public sealed class TestParameterRecord
    {
        [Fact]
        public void TestArrayValuesAreCopied()
        {
            var values = new List<long> { 1, 2 };
            var parameter = ParameterRecord.Create("param", values);

            values.Add(3);

            Assert.Equal(new[] { 1L, 2L }, parameter.GetIntegerArray());
            Assert.Throws<NotSupportedException>(() => ((IList<long>)parameter.GetIntegerArray()).Add(4));
        }

        [Fact]
        public void TestGetWithWrongKind()
        {
            var parameter = ParameterRecord.Create("param", 1L);

            Assert.Equal(ParameterKind.Integer, parameter.Kind);
            Assert.Throws<InvalidCastException>(() => parameter.GetDouble());
            Assert.False(parameter.TryGetDouble(out _));
            Assert.True(parameter.TryGetInteger(out long value));
            Assert.Equal(1L, value);
        }

        [Fact]
        public void TestNotSet()
        {
            var parameter = ParameterRecord.CreateNotSet("param");

            Assert.Equal(ParameterKind.NotSet, parameter.Kind);
            Assert.Throws<InvalidCastException>(() => parameter.GetBool());
            Assert.False(parameter.TryGetString(out _));
            Assert.Equal(parameter, ParameterRecord.CreateFromMessage(parameter.ToMessage()));
        }

        [Fact]
        public void TestNullArguments()
        {
            Assert.Throws<ArgumentNullException>(() => ParameterRecord.Create(null, 1L));
            Assert.Throws<ArgumentNullException>(() => ParameterRecord.Create("param", (string)null));
            Assert.Throws<ArgumentNullException>(() => ParameterRecord.Create("param", (IEnumerable<long>)null));
            Assert.Throws<ArgumentException>(() => ParameterRecord.Create("param", new string[] { "a", null }));
        }

        [Fact]
        public void TestEquality()
        {
            AssertEqual(ParameterRecord.Create("param", 1L), ParameterRecord.Create("param", 1L));
            AssertEqual(ParameterRecord.Create("param", new[] { 1.0, double.NaN }), ParameterRecord.Create("param", new List<double> { 1.0, double.NaN }));
            AssertEqual(ParameterRecord.Create("param", new[] { "a", "b" }), ParameterRecord.Create("param", new[] { "a", "b" }));

            Assert.NotEqual(ParameterRecord.Create("param", 1L), ParameterRecord.Create("param", 1.0));
            Assert.NotEqual(ParameterRecord.Create("param", 1L), ParameterRecord.Create("other", 1L));
            Assert.NotEqual(ParameterRecord.Create("param", new[] { 1L, 2L }), ParameterRecord.Create("param", new[] { 1L }));
            Assert.False(ParameterRecord.Create("param", 1L) == null);
            Assert.True(ParameterRecord.Create("param", 1L) != ParameterRecord.Create("param", 2L));
        }

        [Fact]
        public void TestMessageRoundTrip()
        {
            var parameters = new[]
            {
                ParameterRecord.Create("bool", true),
                ParameterRecord.Create("integer", 1L),
                ParameterRecord.Create("double", 1.5),
                ParameterRecord.Create("string", "text"),
                ParameterRecord.Create("byte_array", new byte[] { 1, 2 }),
                ParameterRecord.Create("bool_array", new[] { true }),
                ParameterRecord.Create("integer_array", new[] { 1L }),
                ParameterRecord.Create("double_array", new[] { 1.5 }),
                ParameterRecord.Create("string_array", new[] { "a" }),
            };

            foreach (ParameterRecord parameter in parameters)
            {
                Parameter message = parameter.ToMessage();
                Assert.Equal((byte)parameter.Kind, message.Value.Type);
                Assert.Equal(parameter, ParameterRecord.CreateFromMessage(message));
            }
        }

        [Fact]
        public void TestToString()
        {
            Assert.Equal("param (Double): 1.5", ParameterRecord.Create("param", 1.5).ToString());
            Assert.Equal("param (StringArray): [\"a\", \"b\"]", ParameterRecord.Create("param", new[] { "a", "b" }).ToString());
        }

        private static void AssertEqual(ParameterRecord expected, ParameterRecord actual)
        {
            Assert.Equal(expected, actual);
            Assert.True(expected == actual);
            Assert.Equal(expected.GetHashCode(), actual.GetHashCode());
        }
    }
}
